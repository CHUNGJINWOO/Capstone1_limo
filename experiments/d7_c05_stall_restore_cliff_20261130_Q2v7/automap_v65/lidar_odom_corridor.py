#!/usr/bin/env python3
"""[Claude-05 2026-11-30] 직진 중 LiDAR odom 속도와 Gazebo 참값 속도의 비를 통로 구간과 그 밖으로 나눠 계산(읽기만, ROS 없음).
입력: 각 실행의 gt.csv(참값, map [m])와 gate_status.csv(Safety Gate의 lidar_speed·wheel_vx [m/s]).
표본: 1 s 창의 참값 속도 ≥ 0.10 m/s이고 |wheel_vx| ≥ 0.10. 통로 구간 = 2.3<y<3.3 그리고 x>0.6 (office 위쪽 긴 통로).
STALL 래치 기준은 바퀴>0.06, LiDAR<0.025가 1.5 s. 사용: python3 -I lidar_odom_corridor.py <실행 폴더>...
"""
import json
import math
import sys

import numpy as np

total = {'corridor': [], 'elsewhere': []}
for run in sys.argv[1:]:
    gt = np.array([[float(v) for v in l.split(',')] for l in open(run + '/gt.csv').read().split()])
    for line in open(run + '/gate_status.csv'):
        t, js = line.rstrip('\n').split('\t', 1)
        t, s = float(t), json.loads(js)
        v, w = s.get('lidar_speed'), s.get('wheel_vx')
        if v is None or w is None:
            continue
        a, b = int(np.searchsorted(gt[:, 0], t - 1.0)), int(np.searchsorted(gt[:, 0], t))
        if b >= len(gt) or b - a < 5:
            continue
        speed = math.hypot(gt[b, 1] - gt[a, 1], gt[b, 2] - gt[a, 2]) / (gt[b, 0] - gt[a, 0])
        if speed < 0.10 or abs(w) < 0.10:
            continue
        key = 'corridor' if (2.3 < gt[b, 2] < 3.3 and gt[b, 1] > 0.6) else 'elsewhere'
        total[key].append((run, v / speed, v < 0.025))
for key, rows in total.items():
    if not rows:
        print(key, '표본 없음')
        continue
    ratio = np.array([q for _, q, _ in rows])
    print('%s n=%d lidar/true median=%.2f p10=%.2f lidar<0.025 비율=%.1f%% 실행=%s' % (
        key, len(rows), np.median(ratio), np.percentile(ratio, 10), 100 * np.mean([b for *_, b in rows]),
        sorted({r.rsplit('/', 1)[-1] for r, _, _ in rows})))
