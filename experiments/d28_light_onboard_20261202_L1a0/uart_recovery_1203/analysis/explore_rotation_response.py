import sqlite3, sys, math, re, datetime as dt, bisect
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
db = sqlite3.connect('file:' + sys.argv[1] + '?mode=ro', uri=True)
def rows(n, a, b):
    i, ty = db.execute('select id,type from topics where name=?', (n,)).fetchone(); c = get_message(ty)
    return [(t/1e9, deserialize_message(d, c)) for t, d in db.execute('select timestamp,data from messages where topic_id=? and timestamp between ? and ? order by timestamp', (i, int(a*1e9), int(b*1e9)))]
ts = lambda s: dt.datetime(2026,12,3,*map(int,s.split(':'))).timestamp()
hm = lambda t: dt.datetime.fromtimestamp(t).strftime('%H:%M:%S.%f')[:10]
for a in ('14:54:52','14:55:20','14:55:00'):
    s = rows('/scan', ts(a), ts(a)+.5)[0][1]
    p = [(0.103 + r*math.cos(s.angle_min+i*s.angle_increment), r*math.sin(s.angle_min+i*s.angle_increment)) for i, r in enumerate(s.ranges) if s.range_min < r < s.range_max]
    q = sorted(p, key=lambda v: math.hypot(*v))[:4]
    print(a, '로봇 중심 최근접', [(round(math.hypot(*v),3), round(v[0],2), round(v[1],2)) for v in q], '정지영역 안 점', sum(0 <= x <= .4 and abs(y) <= .18 for x,y in p))
# 정상 맵핑 구간: 제자리 회전 명령 크기별로 실제 돌았는지(1 s 칸)
IV = [('14:49:15','14:49:55'),('14:52:54','14:55:11'),('14:55:15','14:55:38'),('14:59:39','15:03:50'),('15:08:06','15:10:15'),('15:17:06','15:24:26')]
res = {}
for a, b in IV:
    cs, od = rows('/cmd_vel_smoothed', ts(a), ts(b)), rows('/odom', ts(a), ts(b))
    ct, ot = [t for t,_ in cs], [t for t,_ in od]
    t = ts(a)
    while t < ts(b)-1:
        c = [m for _,m in cs[bisect.bisect_left(ct,t):bisect.bisect_left(ct,t+1)]]
        o = [m for _,m in od[bisect.bisect_left(ot,t+.3):bisect.bisect_left(ot,t+1.3)]]
        if len(c) > 10 and o and all(abs(m.linear.x) < .01 for m in c):
            w = sum(abs(m.angular.z) for m in c)/len(c); r = sum(abs(m.twist.twist.angular.z) for m in o)/len(o)
            if w > .05:
                k = '<0.2' if w < .2 else '0.2~0.35' if w < .35 else '>=0.35'
                sc = rows('/scan', t, t+.3)
                near = False
                if sc:
                    m0 = sc[0][1]
                    near = sum(0 <= .103 + q*math.cos(m0.angle_min+i*m0.angle_increment) <= .4 and abs(q*math.sin(m0.angle_min+i*m0.angle_increment)) <= .18 for i, q in enumerate(m0.ranges) if m0.range_min < q < m0.range_max) > 3
                k = k + (' 정지영역에 점 있음' if near else ' 정지영역 비어 있음')
                x = res.setdefault(k, [0,0]); x[0] += 1; x[1] += r > .05
        t += 1
print('제자리 회전 명령 칸 [전체, 실제로 돈 칸]:', res)
