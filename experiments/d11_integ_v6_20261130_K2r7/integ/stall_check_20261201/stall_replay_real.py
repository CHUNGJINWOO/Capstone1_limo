"""[정지 판정 재생] 실차 기록의 /odom(바퀴)·/odometry/lidar_odom에 Safety Gate의 물리 정지 조건을 그대로 적용해 본다(읽기 전용).

조건(stall_detector_node 기본값): |cmd_vx|≥0.075, |바퀴 vx|≥0.06, LiDAR 속도(최근 3개 위치)<0.025 가 1.5 s 지속.
한계: 기록이 성기거나 끊긴 구간(LiDAR 간격>0.3 s)은 판정하지 않는다. Gate의 처리 시각이 아니라 메시지 시각이다. 참값이 없어
      '바퀴는 도는데 LiDAR 속도 0'이 퇴화인지 실제 헛돎인지는 이 기록만으로 가를 수 없다.
"""
import math
import sys
from collections import deque

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

for path in sys.argv[1:]:
    r = rosbag2_py.SequentialReader()
    try:
        r.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    except RuntimeError as exc:
        print('%s OPEN_FAILED (%s) — 판정 없음' % (path.rstrip('/').split('/')[-2], str(exc)[:60]))
        continue
    r.set_filter(rosbag2_py.StorageFilter(topics=['/odom', '/odometry/lidar_odom', '/cmd_vel']))
    ev = []
    off = []
    while r.has_next():
        topic, data, t = r.read_next()
        if topic == '/cmd_vel':
            ev.append(('c', t * 1e-9, deserialize_message(data, Twist).linear.x))
        else:
            m = deserialize_message(data, Odometry)
            s = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            off.append(t * 1e-9 - s)
            ev.append(('w', s, m.twist.twist.linear.x) if topic == '/odom' else ('l', s, (m.pose.pose.position.x, m.pose.pose.position.y)))
    shift = float(np.median(off))
    ev = sorted([(k, t - shift if k == 'c' else t, v) for k, t, v in ev], key=lambda e: e[1])
    cmd = wheel = (-1e9, 0.0)
    hist = deque(maxlen=3)
    start, episodes, moving, low, ratios = None, [], 0, 0, []
    for k, t, v in ev:
        if k == 'c':
            cmd = (t, v)
            continue
        if k == 'w':
            wheel = (t, v)
            continue
        if hist and t - hist[-1][0] > 0.3:
            hist.clear()
            start = None
        hist.append((t, v))
        if len(hist) < 3:
            continue
        speed = math.dist(hist[0][1], hist[-1][1]) / max(hist[-1][0] - hist[0][0], 1e-3)
        driving = t - cmd[0] < 0.5 and t - wheel[0] < 0.5 and abs(cmd[1]) >= 0.075 and abs(wheel[1]) >= 0.06
        if driving:
            moving += 1
            ratios.append(speed / abs(wheel[1]))
            low += speed < 0.025
        if driving and speed < 0.025:
            start = start if start is not None else t
            if t - start >= 1.5 and (not episodes or episodes[-1][0] != start):
                episodes.append((start, abs(wheel[1])))
        else:
            start = None
    name = path.rstrip('/').split('/')[-2]
    if moving < 20:
        print('%-34s INCONCLUSIVE 판정 가능한 주행 표본 %d' % (name[:34], moving))
        continue
    print('%-34s 주행 표본 %5d | LiDAR/바퀴 속도비 p10 %.2f p50 %.2f | LiDAR<0.025 %.1f%% | 1.5 s 지속(래치 조건) %d건'
          % (name[:34], moving, np.percentile(ratios, 10), np.median(ratios), 100 * low / moving, len(episodes)))
