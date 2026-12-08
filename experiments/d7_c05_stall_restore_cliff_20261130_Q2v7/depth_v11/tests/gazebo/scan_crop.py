#!/usr/bin/env python3
"""SIMULATION 전용(Claude-05, 2026-12-01): Gazebo의 360° /scan_gz_raw를 실차와 같은 ±110° /scan으로 자른다.

왜 필요한가: 11-30 실차 기록의 /scan은 ±110°·244개 광선이다(뒤쪽 140°는 광선 자체가 없다). sim의 360° 입력은 로봇 뒤쪽
costmap을 지워, 실차에는 없는 시작 상태를 만든다(dg1·dg2·dg5: 근처 frontier가 사라져 모든 목표가 거부됨).
광선을 새로 만들거나 값을 바꾸지 않고, 범위 밖 광선만 뺀다. 광선 간격은 sim 값(약 1°)을 그대로 쓴다.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

HALF = math.radians(110.0)


class Crop(Node):
    def __init__(self):
        super().__init__('sim_scan_crop')
        self.pub = self.create_publisher(LaserScan, '/scan', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(LaserScan, '/scan_gz_raw', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, m):
        n, inc, a0 = len(m.ranges), m.angle_increment, m.angle_min
        first = max(0, int(math.ceil((-HALF - a0) / inc - 1e-6)))
        last = min(n - 1, int(math.floor((HALF - a0) / inc + 1e-6)))
        if last <= first:
            return
        m.angle_min, m.angle_max = a0 + first * inc, a0 + last * inc
        m.ranges = m.ranges[first:last + 1]
        if len(m.intensities) == n:
            m.intensities = m.intensities[first:last + 1]
        self.pub.publish(m)


def main():
    rclpy.init()
    try:
        rclpy.spin(Crop())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
