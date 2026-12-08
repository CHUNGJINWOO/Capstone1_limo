"""bag 재생(오프라인): 온보드 위치 감시와 같은 방식의 정합률을 필터 전·후로 계산한다. 아무것도 발행하지 않는다.

학습 메모: 자세는 당시(필터 없는) AMCL 결과를 그대로 쓴다. 필터를 넣었을 때 AMCL 자세가 달라지는 효과는 이 재생으로 알 수 없다.
"""
import bisect, glob, json, math, sqlite3, sys, time
from pathlib import Path
import numpy as np
from PIL import Image
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, LaserScan
from tf2_msgs.msg import TFMessage
from std_msgs.msg import String
sys.path.insert(0, str(Path(__file__).parent))
from tilt_scan_filter import UpEstimator, floor_mask

MAP = 'local_data/field_video/field1205_b5/register'
meta = {k.strip(): v.strip() for k, v in (l.split(':', 1) for l in open(MAP + '/map.yaml') if ':' in l)}
res = float(meta['resolution']); ox, oy, _ = json.loads(meta['origin'])
px = np.array(Image.open(MAP + '/map.pgm')); H, W = px.shape
occ = (255 - px.astype(np.float32)) / 255.0 > float(meta['occupied_thresh']); grid = occ.copy()
for dr in (-1, 0, 1):
    for dc in (-1, 0, 1):
        grid |= np.roll(np.roll(occ, dr, 0), dc, 1)
yawq = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
stamp = lambda s: s.sec + s.nanosec * 1e-9

def ratio(r, a, pose):
    ok = np.isfinite(r) & (r > 0.01) & (r < 64 * .98)
    if ok.sum() < 30:
        return None, int(ok.sum())
    x = pose[0] + r[ok] * np.cos(a[ok] + pose[2]); y = pose[1] + r[ok] * np.sin(a[ok] + pose[2])
    col = np.floor((x - ox) / res).astype(int); row = H - 1 - np.floor((y - oy) / res).astype(int)
    ins = (col >= 0) & (col < W) & (row >= 0) & (row < H); hit = np.zeros(col.size, bool); hit[ins] = grid[row[ins], col[ins]]
    return float(hit.mean()), int(ok.sum())

def run(bag, t0, t1, verbose):
    imu, scans, odom, mapodom, status = [], [], [], [], []
    for f in sorted(glob.glob(bag + '/*.db3')):
        c = sqlite3.connect(f'file:{f}?mode=ro&immutable=1', uri=True)
        ids = {n: i for i, n in c.execute('select id,name from topics')}
        want = {ids[n]: n for n in ('/imu', '/scan', '/tf', '/localization/status') if n in ids}
        q = f'select topic_id,timestamp,data from messages where topic_id in ({",".join(map(str, want))}) and timestamp<? order by timestamp'
        try:
            for tid, ts, d in c.execute(q, (int((t1 + 1) * 1e9),)):
                n = want[tid]; ts *= 1e-9
                if n == '/imu':
                    m = deserialize_message(d, Imu); a, g = m.linear_acceleration, m.angular_velocity
                    imu.append((ts, (a.x, a.y, a.z), (g.x, g.y, g.z)))
                elif ts < t0 - 2:
                    if n == '/tf':
                        for tr in deserialize_message(d, TFMessage).transforms:
                            if tr.header.frame_id == 'map': mapodom.append((ts, tr))
                elif n == '/tf':
                    for tr in deserialize_message(d, TFMessage).transforms:
                        v = (tr.transform.translation.x, tr.transform.translation.y, yawq(tr.transform.rotation))
                        if tr.header.frame_id == 'map': mapodom.append((ts, tr))
                        elif tr.header.frame_id == 'odom': odom.append((stamp(tr.header.stamp), v))
                elif n == '/scan':
                    scans.append((ts, deserialize_message(d, LaserScan)))
                else:
                    status.append((ts, deserialize_message(d, String).data))
        except sqlite3.DatabaseError as e:
            print('db 일부만 읽음', e)
    level = np.mean([np.array(a) / np.linalg.norm(a) for ts, a, g in imu[:2000]], 0); level /= np.linalg.norm(level)
    est, ups = UpEstimator(), []
    for ts, a, g in imu:
        ups.append((ts, est.update(ts, a, g).copy()))
    ut = [u[0] for u in ups]; odom.sort(); ot = [o[0] for o in odom]; mt = [m[0] for m in mapodom]
    rows = []
    for ts, s in scans:
        if not t0 <= ts <= t1: continue
        i = bisect.bisect_left(ot, stamp(s.header.stamp)); j = bisect.bisect_right(mt, ts) - 1; k = bisect.bisect_right(ut, ts) - 1
        if not (0 < i < len(odom)) or j < 0 or k < 0: continue
        (ta, va), (tb, vb) = odom[i - 1], odom[i]; w = (stamp(s.header.stamp) - ta) / max(tb - ta, 1e-6)
        b = (va[0] + w * (vb[0] - va[0]), va[1] + w * (vb[1] - va[1]), va[2] + w * math.remainder(vb[2] - va[2], 2 * math.pi))
        tr = mapodom[j][1].transform; ax, ay, at = tr.translation.x, tr.translation.y, yawq(tr.rotation)
        bx, by = b[0] + 0.103 * math.cos(b[2]), b[1] + 0.103 * math.sin(b[2])
        pose = (ax + math.cos(at) * bx - math.sin(at) * by, ay + math.sin(at) * bx + math.cos(at) * by, at + b[2])
        r = np.array(s.ranges, float); a = s.angle_min + np.arange(r.size) * s.angle_increment
        before = ratio(r, a, pose); m = floor_mask(r, s.angle_min, s.angle_increment, ups[k][1], level)
        rf = r.copy(); rf[m] = np.nan; after = ratio(rf, a, pose)
        u = ups[k][1]; tilt = math.degrees(math.asin(min(1, math.hypot(u[0] - level[0], u[1] - level[1]))))
        rows.append((ts, tilt, before, after, int(m.sum()), pose))
    def longest_low(idx):
        best = cur = 0.0; start = None
        for row in rows:
            v = row[idx][0]
            if v is None or v < 0.40:
                start = start or row[0]; best = max(best, row[0] - start)
            else: start = None
        return best
    tilted = [x for x in rows if x[1] >= 2.0]; level_rows = [x for x in rows if x[1] < 2.0]
    mean = lambda L, i: round(float(np.mean([x[i][0] for x in L if x[i][0] is not None])), 3) if L else None
    low = lambda L, i: round(min(x[i][0] for x in L if x[i][0] is not None), 3) if L else None
    print(f'== {bag.split("/")[-2]} {time.strftime("%H:%M:%S", time.localtime(t0))}-{time.strftime("%H:%M:%S", time.localtime(t1))} 스캔 {len(rows)}')
    print(f'  기울기>=2도 {len(tilted)}개: 정합률 평균 전 {mean(tilted, 2)} 후 {mean(tilted, 3)} / 최소 전 {low(tilted, 2)} 후 {low(tilted, 3)} / 지운 빔 평균 {np.mean([x[4] for x in tilted]) if tilted else 0:.0f} / 남은 점 최소 {min((x[3][1] for x in tilted), default=None)}')
    print(f'  수평 {len(level_rows)}개: 정합률 평균 전 {mean(level_rows, 2)} 후 {mean(level_rows, 3)} / 지운 빔 합 {sum(x[4] for x in level_rows)}')
    print(f'  0.40 미만 최장 지속[s] 전 {longest_low(2):.1f} 후 {longest_low(3):.1f}')
    if verbose:
        seen = set()
        for x in rows:
            s = int(x[0])
            if s not in seen:
                seen.add(s)
                near = [v for t, v in status if abs(t - x[0]) < 0.6]
                rec = None
                if near:
                    try: rec = json.loads(near[-1]).get('match_ratio')
                    except ValueError: pass
                print('   ', time.strftime('%H:%M:%S', time.localtime(s)), f'tilt {x[1]:.1f} 기록 {rec} 재현 {x[2][0] and round(x[2][0], 2)} 필터후 {x[3][0] and round(x[3][0], 2)} 지움 {x[4]}')

L = 'local_data/field_video'
run(L + '/field1205_b9/bag_live/bag', 1796455689, 1796455800, False)
run(L + '/field1205_b9/bag_live/bag', 1796455693, 1796455712, True)
import datetime
base = datetime.datetime(2026, 12, 5, 15, 18, 5).timestamp()
run(L + '/field1205_b7/limo_155911/field1205_b7_bag_150406/bag', base, base + 50, True)
