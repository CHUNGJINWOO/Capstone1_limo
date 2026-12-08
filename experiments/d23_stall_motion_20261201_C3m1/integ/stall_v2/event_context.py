"""[v6s2] 실차 주행 재생에서 새 판정만 래치한 장면의 앞뒤를 0.5 s 간격으로 보여 준다(정답 없음, 읽기 전용).
사용(ROS source): python3 -s -B event_context.py <bag> <시작 s> <끝 s>   (시각은 첫 LiDAR odom 기준)"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import eval_v2 as E  # noqa: E402

d = E.read_bag(sys.argv[1])
t0 = d['/odometry/lidar_odom'][0][0]
a, b = float(sys.argv[2]), float(sys.argv[3])
print('t | cmd vx/wz | wheel vx/wz | gyro z 평균 | LiDAR 이동/1.5s | LiDAR yaw 참고 없음')
t = a
while t <= b:
    pick = lambda key, w=0.5: [r for r in d[key] if t0 + t - w <= r[0] <= t0 + t]
    c, w, g = pick('/cmd_vel'), pick('/odom'), pick('/imu')
    p = pick('/odometry/lidar_odom', 1.5)
    f = lambda rows, i: np.median([r[i] for r in rows]) if rows else math.nan
    print('%5.1f | %5.2f %5.2f | %5.2f %5.2f | %5.2f | %.3f' % (t, f(c, 1), f(c, 2), f(w, 1), f(w, 2), np.mean([r[1] for r in g]) if g else math.nan,
                                                   math.dist(p[0][1:3], p[-1][1:3]) if len(p) > 1 else math.nan))
    t += 0.5
