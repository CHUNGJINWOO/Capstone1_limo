#!/usr/bin/env python3
"""시뮬 LiDAR 에 사각 장애물을 넣거나 뺀다(Domain 231 전용). 구독자 연결을 확인하고 보낸 뒤, /scan 의 해당 방향 거리로 적용을 확인한다.
사용: s0_sim_obstacle.py <x> <y> <반경>   |   s0_sim_obstacle.py none <x> <y>"""
import json, math, os, sys, time
import numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
assert os.environ.get('ROS_DOMAIN_ID') == '231' and os.environ.get('ROS_LOCALHOST_ONLY') == '1'
rm = sys.argv[1] == 'none'; x, y = float(sys.argv[2 if rm else 1]), float(sys.argv[3 if rm else 2]); r = None if rm else float(sys.argv[3])
rclpy.init(); n = rclpy.create_node('s0_sim_obstacle'); p = n.create_publisher(String, '/sim/fault', 10); last = []
n.create_subscription(LaserScan, '/scan', last.append, qos_profile_sensor_data)
end = time.time() + 10
while p.get_subscription_count() < 2 and time.time() < end:        # sim_base 와 sim_lidar 둘 다 연결될 때까지
    rclpy.spin_once(n, timeout_sec=0.1)
for attempt in range(4):                                            # 적용이 /scan 에서 확인될 때까지 다시 보낸다
    time.sleep(0.5)
    for _ in range(5):
        p.publish(String(data=json.dumps({'lidar_obstacle': None if rm else [x, y, r]}))); rclpy.spin_once(n, timeout_sec=0.2)
    last.clear(); end = time.time() + 5
    while len(last) < 5 and time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.1)
    s = last[-1]; a = s.angle_min + np.arange(len(s.ranges)) * s.angle_increment; i = int(np.argmin(np.abs(a - math.atan2(y, x - 0.103))))
    d, exp = s.ranges[i], math.hypot(x - 0.103, y)
    ok = (d > exp + 0.3) if rm else (abs(d - exp) < 0.2)
    if ok:
        break
print(('OK ' if ok else 'FAIL ') + f'scan range toward target {d:.3f} m (target center {exp:.3f} m, removed={rm})'); sys.exit(0 if ok else 1)
