#!/usr/bin/env python3
"""[12-01] 개발 기록 auto_map_resumed 에서 '바퀴는 회전, 자이로는 아님' 구간을 0.5 s 간격으로 출력(읽기 전용).
사용(저장소 루트, ROS source 뒤): python3 -s -B <이 파일>"""
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).parent))
import dev_signals as S

for path in [p for p in S.DEV if 'resumed' in p]:
    d = S.read(path)
    o, i, l, c = d['/odom'], d['/imu'], d['/odometry/lidar_odom'], d['/cmd_vel_raw']
    bad = []
    for t in np.arange(o[0, 0], o[-1, 0] - 1.5, 0.25):
        W, I = S.seg(o, t, t + 1.5), S.seg(i, t, t + 1.5)
        if len(W) > 20 and len(I) > 50 and np.mean(np.abs(W[:, 2]) >= 0.2) >= 0.9 and abs(S.integ(W, 2)) >= 0.15 and S.integ(I, 1) / S.integ(W, 2) < 0.3:
            bad.append(t)
    print('조건 창', len(bad), '시작', bad[:1] and round(bad[0] - o[0, 0], 1), '끝', bad[-1:] and round(bad[-1] - o[0, 0], 1))
    if not bad:
        continue
    print(' t   cmd_v cmd_w | wheel_v wheel_w | gyro_w | lidar_속도 lidar_yaw율 | accel_std')
    for t in np.arange(bad[0] - 3, bad[-1] + 5, 0.5):
        W, I, P, C = (S.seg(a, t, t + 0.5) for a in (o, i, l, c))
        f = lambda a, k: float(np.mean(a[:, k])) if len(a) else float('nan')
        sp = yr = float('nan')
        if len(P) >= 3:
            dt = P[-1, 0] - P[0, 0]
            sp = np.hypot(P[-1, 1] - P[0, 1], P[-1, 2] - P[0, 2]) / dt
            yr = np.diff(np.unwrap(P[:, 3])).sum() / dt
        acc = float(np.std(np.linalg.norm(I[:, 2:5], axis=1))) if len(I) else float('nan')
        print('%5.1f %6.3f %6.3f | %6.3f %6.3f | %6.3f | %6.3f %7.3f | %.3f' % (t - bad[0], f(C, 1), f(C, 2), f(W, 1), f(W, 2), f(I, 1), sp, yr, acc))
