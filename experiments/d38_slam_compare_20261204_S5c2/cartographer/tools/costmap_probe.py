#!/usr/bin/env python3
"""[격리 시험] Nav2 global costmap 이 Cartographer 지도(/map 3값)의 벽을 장애물로 받았는지 센다. 읽기만."""
import sys
import time
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile

rclpy.init()
n = rclpy.create_node('costmap_probe')
last = {}
latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
n.create_subscription(OccupancyGrid, '/map', lambda m: last.update(map=m), latched)
n.create_subscription(OccupancyGrid, '/global_costmap/costmap', lambda m: last.update(cost=m), latched)
end = time.monotonic() + 30
while time.monotonic() < end and len(last) < 2:
    rclpy.spin_once(n, timeout_sec=0.2)
if len(last) < 2:
    print('FAIL 미수신', list(last))
    sys.exit(1)
m, c = last['map'], last['cost']
occ = sum(1 for v in m.data if v == 100)
lethal, free, unknown = sum(1 for v in c.data if v == 100), sum(1 for v in c.data if v == 0), sum(1 for v in c.data if v < 0)
print('map %dx%d 점유 %d · global_costmap %dx%d lethal %d free %d unknown %d' % (m.info.width, m.info.height, occ, c.info.width, c.info.height, lethal, free, unknown))
sys.exit(0 if occ > 200 and lethal >= occ // 2 and free > 500 else 1)
