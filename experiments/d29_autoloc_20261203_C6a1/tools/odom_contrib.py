#!/usr/bin/env python3
"""[Claude-06] 맵핑 rosbag에서 바퀴 odom·EKF·SLAM 이동량 비교(2 m 구간). SLAM도 추정이며 참값이 아니다. 사용: python3 -s odom_contrib.py <bag> <out.json> [상한 s]"""
import bisect, json, math, sys
from pathlib import Path
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
yaw = lambda q: math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
wrap = lambda a: (a+math.pi) % (2*math.pi)-math.pi
bag, out = sys.argv[1], Path(sys.argv[2]); tmax = float(sys.argv[3]) if len(sys.argv) > 3 else 1e18
assert not out.exists()
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
types = {t.name: t.type for t in r.get_all_topics_and_types()}; want = ['/tf', '/odom']; r.set_filter(rosbag2_py.StorageFilter(topics=want)); cls = {k: get_message(types[k]) for k in want}
wheel, ekf, mo = [], [], []; t0 = None
while r.has_next():
    tp, d, t = r.read_next(); t0 = t0 or t; t = t*1e-9
    if t-t0*1e-9 > tmax: break
    m = deserialize_message(d, cls[tp])
    if tp == '/odom': p = m.pose.pose; wheel.append((t, p.position.x, p.position.y, yaw(p.orientation), m.twist.twist.linear.x, m.twist.twist.angular.z))
    else:
        for tr in m.transforms:
            v = (t, tr.transform.translation.x, tr.transform.translation.y, yaw(tr.transform.rotation))
            if tr.header.frame_id == 'odom' and tr.child_frame_id == 'base_footprint': ekf.append(v)
            elif tr.header.frame_id == 'map' and tr.child_frame_id == 'odom': mo.append(v)
te = [e[0] for e in ekf]; tm = [e[0] for e in mo]; tw = [e[0] for e in wheel]
def at(S, T, t): return S[min(max(bisect.bisect_right(T, t)-1, 0), len(S)-1)]
grid = np.arange(max(te[0], tm[0], tw[0]), min(te[-1], tw[-1]), 0.2)
def slam(t):
    a, b = at(mo, tm, t), at(ekf, te, t); c, s = math.cos(a[3]), math.sin(a[3]); return (a[1]+c*b[1]-s*b[2], a[2]+s*b[1]+c*b[2], wrap(a[3]+b[3]))
S = [slam(t) for t in grid]; E = [at(ekf, te, t)[1:4] for t in grid]; W = [at(wheel, tw, t)[1:4] for t in grid]
segs = []; i = 0
while i < len(grid)-1:
    ls = le = lw = 0.0; j = i; bad = False
    while j < len(grid)-1 and le < 2.0:
        de = math.dist(E[j][:2], E[j+1][:2]); le += de; ls += math.dist(S[j][:2], S[j+1][:2]); lw += math.dist(W[j][:2], W[j+1][:2]); bad |= de > .3 or math.dist(S[j][:2], S[j+1][:2]) > .5; j += 1
    if le >= 2.0 and not bad:
        net = lambda P: math.dist(P[i][:2], P[j][:2]); dy = lambda P: wrap(P[j][2]-P[i][2])
        turn = sum(abs(wrap(E[k+1][2]-E[k][2])) for k in range(i, j))
        segs.append(dict(t=float(grid[i]-grid[0]), ekf_net=net(E), slam_net=net(S), wheel_net=net(W), turn_total_deg=math.degrees(turn),
                         dyaw_ekf_minus_slam_deg=math.degrees(wrap(dy(E)-dy(S))), dyaw_wheel_minus_slam_deg=math.degrees(wrap(dy(W)-dy(S))),
                         rel_err_m=math.hypot(*(np.subtract(*[(lambda P: np.array([math.cos(-P[i][2])*(P[j][0]-P[i][0])-math.sin(-P[i][2])*(P[j][1]-P[i][1]), math.sin(-P[i][2])*(P[j][0]-P[i][0])+math.cos(-P[i][2])*(P[j][1]-P[i][1])]))(Q) for Q in (E, S)])))))
    i = max(j, i+1)
def q(k): v = np.abs([s[k] for s in segs]); return dict(med=float(np.median(v)), p90=float(np.percentile(v, 90)), max=float(v.max()))
straight = [s for s in segs if s['turn_total_deg'] < 30 and s['slam_net'] > 1.5]
ratio = np.array([s['ekf_net']/s['slam_net'] for s in straight]) if straight else np.array([])
res = dict(bag=bag, n_segments=len(segs), n_straight=len(straight), ekf_over_slam_straight=None if not straight else dict(med=float(np.median(ratio)), p10=float(np.percentile(ratio, 10)), p90=float(np.percentile(ratio, 90))),
           rel_err_per_2m=q('rel_err_m'), yaw_err_deg_ekf=q('dyaw_ekf_minus_slam_deg'), yaw_err_deg_wheel=q('dyaw_wheel_minus_slam_deg'), segments=segs)
out.parent.mkdir(parents=True, exist_ok=True); out.write_text(json.dumps(res, indent=1)); print(json.dumps({k: v for k, v in res.items() if k != 'segments'}))
