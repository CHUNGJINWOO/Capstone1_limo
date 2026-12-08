#!/usr/bin/env python3
"""auto_map_full 연속 재생에서 새로 생긴 래치 시각 주변을 원 기록으로 확인(원래 Safety Gate 출력 /cmd_vel 포함). 읽기 전용.
사용(stall_eval, ROS source 뒤): python3 -s -B tools/latch_ctx.py runs/<eval_real 폴더>"""
import math, pickle, sys
from pathlib import Path
import numpy as np
import rosbag2_py
from geometry_msgs.msg import Twist
from rclpy.serialization import deserialize_message

REPO = Path(__file__).resolve().parents[4]
d = pickle.load(open(Path(sys.argv[1]) / 'cache.pkl', 'rb'))['auto_map_full']
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=str(REPO / 'local_data/raw_results/limo_runs/20261119_auto_map_full/rosbag/limo_run_bag_0.db3'), storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
r.set_filter(rosbag2_py.StorageFilter(topics=['/cmd_vel', '/cmd_vel_raw']))
out, raw, rawr = [], [], []
while r.has_next():
    n, b, ts = r.read_next()
    m = deserialize_message(b, Twist)
    (out if n == '/cmd_vel' else rawr).append((ts * 1e-9, m.linear.x, m.angular.z))
shift = rawr[0][0] - d['cmd'][0][0]
out = np.array([(t - shift, v, w) for t, v, w in out])
t0 = d['scan'][0][0]
A = {k: (np.array([x[0] for x in d[k]]), np.array([x[1] for x in d[k]], float)) for k in ('cmd', 'wheel', 'imu', 'lid')}
for at in (85.34, 197.86, 270.12, 296.2, 302.3):
    print('\n== t=%.2f  (0.5 s 평균)  dt | 명령 v w | 원 Gate 출력 v w | 바퀴 v w | 자이로 | LiDAR 이동[m] yaw[rad]' % at)
    for dt in np.arange(-3.0, 3.01, 0.5):
        a, b = t0 + at + dt - 0.5, t0 + at + dt
        def mean(k):
            T, V = A[k]; s = V[(T >= a) & (T < b)]
            return s.mean(0) if len(s) else np.full(2, np.nan)
        o = out[(out[:, 0] >= a) & (out[:, 0] < b)]
        o = o[:, 1:].mean(0) if len(o) else (np.nan, np.nan)
        T, V = A['lid']; s = V[(T >= a) & (T <= b + 0.05)]
        mv = math.hypot(*(s[-1, :2] - s[0, :2])) if len(s) > 1 else np.nan
        yw = np.diff(np.unwrap(s[:, 2])).sum() if len(s) > 1 else np.nan
        c, w = mean('cmd'), mean('wheel'); g = mean('imu')
        print('%5.1f | %6.3f %6.3f | %6.3f %6.3f | %6.3f %6.3f | %6.3f | %.3f %6.3f' % (dt, c[0], c[1], o[0], o[1], w[0], w[1], np.mean(g), mv, yw))
    # 래치 앞 5 s 의 바퀴 적분 거리와 LiDAR 이동 거리
    T, V = A['wheel']; s = (T >= t0 + at - 5) & (T < t0 + at)
    wd = float(np.sum(0.5 * (V[s, 0][1:] + V[s, 0][:-1]) * np.diff(T[s])))
    T, V = A['lid']; q = V[(T >= t0 + at - 5) & (T < t0 + at)]
    print('  래치 앞 5 s: 바퀴 적분 %.3f m, LiDAR 경로 %.3f m / 순이동 %.3f m' % (wd, np.hypot(*np.diff(q[:, :2], axis=0).T).sum(), math.hypot(*(q[-1, :2] - q[0, :2]))))
