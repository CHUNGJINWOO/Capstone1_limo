#!/usr/bin/env python3
"""/costmap/costmap(OccupancyGrid)를 받아 치명(100)·팽창(1~99) 셀 수를 기록한다. 동시에 /scan 을 odom 으로 옮긴 유효 점 수도 센다.
사용: count_costmap.py <출력 json> <관측 초>"""
import json, sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


class C(Node):
    def __init__(self):
        super().__init__('costmap_counter', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.buf = Buffer(); TransformListener(self.buf, self)
        self.rows = []; self.scans = []
        q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/costmap/costmap', self.on_map, q)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)

    def on_map(self, m):
        d = np.array(m.data, dtype=np.int16)
        self.rows.append({'lethal': int((d >= 99).sum()), 'inflated': int(((d > 0) & (d < 99)).sum()), 'cells': int(d.size)})

    def on_scan(self, s):
        r = np.array(s.ranges); ok = np.isfinite(r) & (r > s.range_min) & (r < 3.0)
        try:
            t = self.buf.lookup_transform('odom', s.header.frame_id, rclpy.time.Time())
            z = round(t.transform.translation.z, 4)
        except Exception:
            z = None
        self.scans.append({'valid_within_3m': int(ok.sum()), 'laser_z_in_odom': z})


rclpy.init(); n = C(); end = time.time() + float(sys.argv[2])
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.1)
res = {'maps': len(n.rows), 'lethal_max': max([r['lethal'] for r in n.rows] or [None]), 'lethal_last': n.rows[-1]['lethal'] if n.rows else None,
       'inflated_last': n.rows[-1]['inflated'] if n.rows else None, 'scans': len(n.scans),
       'scan_valid_median': float(np.median([s['valid_within_3m'] for s in n.scans])) if n.scans else None,
       'laser_z_values': sorted({s['laser_z_in_odom'] for s in n.scans if s['laser_z_in_odom'] is not None})}
json.dump(res, open(sys.argv[1], 'w'), indent=1); print(json.dumps(res))
