#!/usr/bin/env python3
"""[모의 전용·가정] 정지 상태의 LIMO가 약한 제자리 회전 명령에는 돌지 않는 것을 흉내 낸다. /sim/drive_cmd → /sim/drive_db.

학습 메모
  * 근거: 12-03 기록에서 벽 앞 0.2 rad/s 미만 제자리 회전 명령 35칸 모두 회전 없음. 원인이 마찰인지는 확정되지 않았다 → 이 모형은 '가정'이다.
  * 정지 마찰만 흉내: 지금 돌고 있지 않고(직전 출력 |wz|<0.05), 전진 성분이 거의 없고, |wz|<threshold이면 0. 이미 돌고 있으면 그대로.
  * threshold:=0 이면 이상적인 구동(비교용).
"""
import os

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

assert os.environ.get('ROS_LOCALHOST_ONLY') == '1', 'isolated sim only'


class Deadband(Node):
    def __init__(self):
        super().__init__('sim_deadband')
        self.th = float(self.declare_parameter('threshold', 0.2).value)
        self.last_w = 0.0
        self.pub = self.create_publisher(Twist, '/sim/drive_db', 10)
        self.create_subscription(Twist, '/sim/drive_cmd', self.on, 20)
        self.get_logger().info('sim deadband threshold %.2f rad/s' % self.th)

    def on(self, m):
        if abs(m.linear.x) < 0.02 and abs(self.last_w) < 0.05 and abs(m.angular.z) < self.th:
            m.angular.z = 0.0
        self.last_w = m.angular.z
        self.pub.publish(m)


def main():
    rclpy.init()
    node = Deadband()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


main()
