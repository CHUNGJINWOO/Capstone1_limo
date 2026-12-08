#!/usr/bin/env python3
"""[Claude-06 12-02 후보] /odom·/imu → 검사 → /localization/odom_gated·/localization/imu_gated(robot_localization 입력).
[출력] /localization/status(JSON 2 Hz: 입력 건강·거부 계수·EKF 출력 유한성). 속도 명령·TF를 내지 않는다."""
import json
import math
import sys
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import String

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ekf_input_gate_core as core                                    # noqa: E402

BASE = 'base_footprint'


def ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class EkfInputGate(Node):
    def __init__(self):
        super().__init__('ekf_input_gate')
        self.gate = core.Gate()
        rel = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_odom = self.create_publisher(Odometry, '/localization/odom_gated', rel)
        self.pub_imu = self.create_publisher(Imu, '/localization/imu_gated', rel)
        self.pub_status = self.create_publisher(String, '/localization/status', QoSProfile(depth=1))
        self.create_subscription(Odometry, '/odom', self.on_odom, rel)
        self.create_subscription(Imu, '/imu', self.on_imu, rel)          # limo_base는 Reliable로 발행
        self.create_subscription(Odometry, '/odometry/filtered', self.on_ekf, rel)
        self.ekf_bad = 0
        self.create_timer(0.5, self.tick, clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME))

    def on_odom(self, m):
        t = m.twist.twist
        v = self.gate.wheel(m.header.frame_id, m.child_frame_id, ns(m.header.stamp), self.get_clock().now().nanoseconds, time.monotonic(),
                            t.linear.x, t.linear.y, t.angular.z)
        if v is None:
            return
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = m.header.stamp, 'odom', BASE
        o.twist.twist.linear.x, o.twist.twist.linear.y = v['vx'], v['vy']
        cov = [0.0] * 36
        cov[0], cov[7] = v['var_vx'], v['var_vy']
        for i in (14, 21, 28, 35):
            cov[i] = 1.0
        o.twist.covariance = cov
        o.pose.covariance = [1.0e3 if i % 7 == 0 else 0.0 for i in range(36)]     # 위치는 쓰지 않는다
        o.pose.pose.orientation.w = 1.0
        self.pub_odom.publish(o)

    def on_imu(self, m):
        v = self.gate.imu(m.header.frame_id, ns(m.header.stamp), self.get_clock().now().nanoseconds, time.monotonic(), m.angular_velocity.z)
        if v is None:
            return
        o = Imu()
        o.header.stamp, o.header.frame_id = m.header.stamp, BASE
        o.angular_velocity.z = v['wz']
        o.angular_velocity_covariance = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, v['var_wz']]
        o.orientation_covariance[0] = -1.0
        o.linear_acceleration_covariance[0] = -1.0
        o.orientation.w = 1.0
        self.pub_imu.publish(o)

    def on_ekf(self, m):
        p, q, t = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
        if not all(math.isfinite(v) for v in (p.x, p.y, q.z, q.w, t.linear.x, t.angular.z, *m.pose.covariance, *m.twist.covariance)):
            self.ekf_bad += 1

    def tick(self):
        ok, reasons = self.gate.health(time.monotonic())
        self.pub_status.publish(String(data=json.dumps({'ok': ok and self.ekf_bad == 0, 'reasons': reasons, 'ekf_nonfinite_outputs': self.ekf_bad,
                                                        'counts': self.gate.counts})))


def main():
    rclpy.init()
    node = EkfInputGate()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
