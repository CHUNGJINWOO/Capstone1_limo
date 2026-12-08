# 정상 맵핑 구간(고장 뒤 래치 구간 제외)의 정지 비율·이동 거리·목표 교체를 bag과 launch.log에서 센다
import sqlite3, sys, math, re, datetime as dt, bisect
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
db = sqlite3.connect('file:' + sys.argv[1] + '?mode=ro', uri=True)
def rows(n, a, b):
    i, ty = db.execute('select id,type from topics where name=?', (n,)).fetchone(); c = get_message(ty)
    return [(t/1e9, deserialize_message(d, c)) for t, d in db.execute('select timestamp,data from messages where topic_id=? and timestamp between ? and ? order by timestamp', (i, int(a*1e9), int(b*1e9)))]
ts = lambda s: dt.datetime(2026,12,3,*map(int,s.split(':'))).timestamp()
hm = lambda t: dt.datetime.fromtimestamp(t).strftime('%H:%M:%S')
IV = [('14:49:15','14:49:55'),('14:52:54','14:55:11'),('14:55:15','14:55:38'),('14:59:39','15:03:50'),('15:08:06','15:10:15'),('15:17:06','15:24:26')]
log = open(sys.argv[2], errors='replace').read().splitlines()
P = re.compile(r'\[(\d{10}\.\d+)\] \[(\w+[\w.]*)\]: (.*)')
ev = [(float(m[1]), m[2], m[3]) for m in map(P.search, log) if m]
tot = dict(T=0, still=0, nocmd=0, blocked=0, rot=0, fwd=0, dist=0, net=0)
runs = []; goals = []
for a, b in IV:
    a, b = ts(a), ts(b)
    od = rows('/odom', a, b); cn = rows('/cmd_vel_nav', a-1, b); cs = rows('/cmd_vel_smoothed', a-1, b)
    ct = [t for t,_ in cn]; st = [t for t,_ in cs]
    def last(T, R, t):
        k = bisect.bisect_right(T, t) - 1
        return R[k][1] if k >= 0 and t - T[k] < 0.4 else None
    t = a; ok = 0; still_start = None
    k = 0; ot = [x for x,_ in od]
    while t < b:
        i, j = bisect.bisect_left(ot, t), bisect.bisect_left(ot, t+0.5)
        w = od[i:j]
        if w:
            v = sum(m.twist.twist.linear.x for _,m in w)/len(w); z = sum(m.twist.twist.angular.z for _,m in w)/len(w)
            tot['T'] += .5
            c = last(ct, cn, t+.45); s = last(st, cs, t+.45)
            want = any(x is not None and (abs(x.linear.x) > .02 or abs(x.angular.z) > .08) for x in (c, s))
            still = abs(v) < .02 and abs(z) < .08
            if still:
                tot['still'] += .5; tot['blocked' if want else 'nocmd'] += .5
                if still_start is None: still_start = [t, 0]
                still_start[1] += want * .5
            else:
                if abs(v) < .02: tot['rot'] += .5
                else: tot['fwd'] += .5
                if still_start and t - still_start[0] >= 8: runs.append((t - still_start[0], still_start[1], still_start[0]))
                still_start = None
            tot['dist'] += abs(v)*.5
        t += .5
    if still_start and b - still_start[0] >= 8: runs.append((b - still_start[0], still_start[1], still_start[0]))
    for et, node, msg in ev:
        if a <= et < b and node == 'bt_navigator':
            m = re.match(r'Begin navigating from current location \((.+?), (.+?)\) to \((.+?), (.+?)\)', msg)
            if m: goals.append((et, tuple(map(float, m.groups()))))
print({k: round(v,1) for k,v in tot.items()})
print('8초 이상 연속 정지:', len(runs), '합', round(sum(r[0] for r in runs)))
for d, w, t0 in sorted(runs, reverse=True)[:10]:
    near = [f'{n}:{m[:60]}' for et,n,m in ev if t0 <= et <= t0+d and any(k in m for k in ('Failed','PolygonStop','Running','회전 탈출','failed','Clear','clear'))]
    print(f'  {hm(t0)} {d:.0f}s (그중 명령 있음 {w:.0f}s)', near[:4])
n = sum(1 for et,nd,m in ev if 'preemption' in m and any(ts(a)<=et<ts(b) for a,b in IV))
print('목표 시작 로그', len(goals), '| 목표 교체(preemption)', n)
cnt = {}
for et,nd,m in ev:
    if any(ts(a)<=et<ts(b) for a,b in IV):
        for k in ('Failed to make progress','failed to create plan','backup failed','Running spin','Running backup','Robot to stop due','Received request to clear entirely the global','회전 탈출 통과'):
            if k in m: cnt[k] = cnt.get(k,0)+1
print(cnt)

print('---- 목표 왕복')
d = lambda p, q: math.hypot(p[0]-q[0], p[1]-q[1])
G = [(t, g[2:]) for t, g in goals]
gaps = sorted(b[0]-a[0] for a, b in zip(G, G[1:]) if b[0]-a[0] < 60)
print('목표 간격 중앙값', round(gaps[len(gaps)//2], 1))
jump = sum(1 for a, b in zip(G, G[1:]) if b[0]-a[0] < 60 and d(a[1], b[1]) > 1.0)
same = sum(1 for a, b in zip(G, G[1:]) if b[0]-a[0] < 60 and d(a[1], b[1]) < 0.3)
flips = []; seg = []
for t, g in G:
    if not seg or d(seg[-1][1], g) > 1.0: seg.append((t, g))
for x, y, z in zip(seg, seg[1:], seg[2:]):
    if d(x[1], z[1]) < 0.5 and z[0]-x[0] < 45: flips.append((hm(x[0]), x[1], y[1]))
print(f'1 m 넘게 바뀐 교체 {jump}, 0.3 m 이내(사실상 같은 목표 재전송) {same}, 45 s 안 A→B→A 왕복 {len(flips)}')
for f in flips[:8]: print('  ', f)
print('---- 30 s 창의 순이동 / EKF 경로길이')
res = []
for a, b in IV:
    ek = rows('/odometry/filtered', ts(a), ts(b)); et = [x for x,_ in ek]
    t = ts(a)
    while t + 30 <= ts(b):
        w = ek[bisect.bisect_left(et, t):bisect.bisect_left(et, t+30)]
        p = [(m.pose.pose.position.x, m.pose.pose.position.y) for _, m in w[::10]]
        if len(p) > 5:
            L = sum(d(x, y) for x, y in zip(p, p[1:])); N = d(p[0], p[-1])
            yaw = [2*math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w) for _, m in w[::10]]
            Y = sum(abs(math.atan2(math.sin(y-x), math.cos(y-x))) for x, y in zip(yaw, yaw[1:]))
            res.append((hm(t), L, N, Y))
        t += 30
print('창', len(res), '| 순이동<0.5 m', sum(r[2] < .5 for r in res), '| <1.0 m', sum(r[2] < 1 for r in res), '| 순이동 중앙값', round(sorted(r[2] for r in res)[len(res)//2], 2), '| 회전 누적 중앙값(rad)', round(sorted(r[3] for r in res)[len(res)//2], 1))
print('---- 명령 있는데 정지한 대표 구간')
for hhmm in ('14:54:51', '15:09:53', '15:03:20'):
    t = ts(hhmm)
    for k in range(0, 14, 2):
        def pk(n):
            r = rows(n, t+k, t+k+2)
            if not r: return '-'
            return '(%+.2f,%+.2f)' % (max((m.linear.x for _,m in r), key=abs), max((m.angular.z for _,m in r), key=abs))
        o = rows('/odom', t+k, t+k+2); sc = rows('/scan', t+k, t+k+.3)
        front = None
        if sc:
            s = sc[0][1]
            vals = [r*math.cos(s.angle_min+i*s.angle_increment) for i, r in enumerate(s.ranges) if s.range_min < r < s.range_max and abs(r*math.sin(s.angle_min+i*s.angle_increment)) < .18 and math.cos(s.angle_min+i*s.angle_increment) > 0]
            front = round(min(vals), 2) if vals else None
        print(f'  {hm(t+k)} nav{pk("/cmd_vel_nav")} smooth{pk("/cmd_vel_smoothed")} odom vx {max((m.twist.twist.linear.x for _,m in o), key=abs, default=0):+.2f} wz {max((m.twist.twist.angular.z for _,m in o), key=abs, default=0):+.2f} 전방통로 LiDAR 최근접 x={front}')
