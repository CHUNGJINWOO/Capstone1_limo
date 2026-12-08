#!/usr/bin/env python3
"""[모의 전용] 단순 배회 운전: 앞이 비면 전진, 아니면 빈 쪽으로 회전. /sim/drive_cmd 에만 낸다(Gazebo 격리 실행).

사용: wander.py <모의 초>. 실차용이 아니다(안전 계층을 거치지 않는다).
"""
import math
import os
import sys

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

assert os.environ.get('ROS_LOCALHOST_ONLY') == '1' and os.environ.get('IGN_PARTITION'), 'isolated sim only'


class Wander(Node):
    def __init__(self, sec):
        super().__init__('sim_wander', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.scan, self.t0, self.sec, self.turn = None, None, sec, 0.0
        self.done = False
        self.pub = self.create_publisher(Twist, '/sim/drive_cmd', 10)
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.create_timer(0.1, self.tick)

    def nearest(self, lo, hi):
        s = self.scan
        v = [r for i, r in enumerate(s.ranges) if lo <= math.degrees(s.angle_min + i * s.angle_increment) <= hi and r > s.range_min]
        return min(v, default=float('inf'))

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.scan is None or now <= 0:
            return
        self.t0 = self.t0 or now
        t = Twist()
        if now - self.t0 >= self.sec:
            self.done = True
        else:
            front = self.nearest(-30, 30)
            if self.turn == 0.0 and front < 0.75:
                self.turn = 0.5 if self.nearest(30, 100) > self.nearest(-100, -30) else -0.5
            elif self.turn != 0.0 and front > 1.3:
                self.turn = 0.0
            if self.turn:
                t.angular.z = self.turn
            else:
                t.linear.x = 0.25
                l, r = self.nearest(30, 100), self.nearest(-100, -30)
                t.angular.z = 0.3 if r < 0.45 else -0.3 if l < 0.45 else 0.0
        self.pub.publish(t)


def main():
    rclpy.init()
    node = Wander(float(sys.argv[1]))
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=0.2)


main()
