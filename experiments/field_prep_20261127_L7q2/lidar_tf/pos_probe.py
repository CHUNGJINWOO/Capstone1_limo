#!/usr/bin/env python3
"""/costmap/costmap 을 sim time 2 s 간격으로 저장한다(위치 대조용). 사용: pos_probe.py <출력 npz> <벽시계 초>"""
import sys, time
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid

rclpy.init(); n = rclpy.create_node('pos_probe'); S = []; last = [0.0]


def on(m):
    t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    if t - last[0] < 2.0:
        return
    last[0] = t
    S.append((t, m.info.resolution, m.info.origin.position.x, m.info.origin.position.y, m.info.width, m.info.height, np.array(m.data, dtype=np.int8)))


n.create_subscription(OccupancyGrid, '/costmap/costmap', on, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
end = time.time() + float(sys.argv[2])
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.1)
np.savez_compressed(sys.argv[1], meta=np.array([s[:6] for s in S], dtype=float), **{f'g{i}': s[6] for i, s in enumerate(S)})
print('saved', len(S))
