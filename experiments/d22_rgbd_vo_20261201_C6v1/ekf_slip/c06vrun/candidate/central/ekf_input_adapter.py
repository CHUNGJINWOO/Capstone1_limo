#!/usr/bin/env python3
"""[EKF 후보 2026-12-01] robot_localization 입력 어댑터 노드(Central 내부 토픽만 사용). 판정은 ekf_adapter_core.py.

[입력] /d5/edge/wheel_odom(바퀴, central_net --wheel-odom-topic /odom일 때만) · /d3/edge/imu · /d5/icp_odom(ingress가 검사한 Edge ICP)
  · /scan(퇴화 지표). [출력] /d5/ekf/in/{wheel,imu,icp} (frame을 base_footprint로 통일; base_footprint→base_link→imu_link는
  실차 정적 TF에서 회전·평면 이동 없음) · /d5/ekf/health(JSON, 10 Hz). 속도 명령·TF를 내지 않는다.
"""
import argparse
import json
import sys
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ekf_adapter_core as core                                       # noqa: E402

BASE = 'base_footprint'


def ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class EkfInput(Node):
    def __init__(self, mode):
        super().__init__('ekf_input_adapter')
        self.core = core.Adapter(mode)
        rel = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
        self.out = {'wheel': self.create_publisher(Odometry, '/d5/ekf/in/wheel', rel),
                    'imu': self.create_publisher(Imu, '/d5/ekf/in/imu', rel),
                    'icp': self.create_publisher(Odometry, '/d5/ekf/in/icp', rel)}
        self.health_pub = self.create_publisher(String, '/d5/ekf/health', QoSProfile(depth=1))
        self.create_subscription(Odometry, '/d5/icp_odom', self.on_icp, rel)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        if 'wheel' in self.core.required:
            self.create_subscription(Odometry, '/d5/edge/wheel_odom', self.on_wheel, rel)
        if 'imu' in self.core.required:
            self.create_subscription(Imu, '/d3/edge/imu', self.on_imu, qos_profile_sensor_data)
        self.logged = None
        self.create_timer(0.1, self.tick, clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME))

    def now_ns(self):
        return self.get_clock().now().nanoseconds

    def on_scan(self, m):
        self.core.scan(ns(m.header.stamp), core.forward_information(m.ranges, m.angle_min, m.angle_increment, m.range_min, m.range_max))

    @staticmethod
    def odom(stamp, v):
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'odom', BASE
        o.twist.twist.linear.x, o.twist.twist.linear.y = float(v['vx']), float(v['vy'])
        o.twist.twist.angular.z = float(v.get('wz', 0.0))
        cov = [0.0] * 36
        cov[0], cov[7], cov[35] = v['var_vx'], v['var_vy'], v.get('var_wz', 1.0)
        for i in (14, 21, 28):
            cov[i] = 1.0
        o.twist.covariance = cov
        o.pose.covariance = [1.0e3 if i % 7 == 0 else 0.0 for i in range(36)]    # 위치는 쓰지 않는다(설정에서도 끔)
        o.pose.pose.orientation.w = 1.0
        return o

    def on_wheel(self, m):
        if m.header.frame_id != 'odom' or m.child_frame_id not in ('base_link', BASE):
            self.core._count('wheel:FRAME')
            return
        v = self.core.wheel(ns(m.header.stamp), self.now_ns(), time.monotonic(), m.twist.twist.linear.x, m.twist.twist.linear.y)
        if v:
            self.out['wheel'].publish(self.odom(m.header.stamp, v))

    def on_imu(self, m):
        if m.header.frame_id not in ('imu_link', BASE):
            self.core._count('imu:FRAME')
            return
        v = self.core.imu(ns(m.header.stamp), self.now_ns(), time.monotonic(), m.angular_velocity.z)
        if v:
            o = Imu()
            o.header.stamp, o.header.frame_id = m.header.stamp, BASE
            o.angular_velocity.z = float(v['wz'])
            o.angular_velocity_covariance = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, v['var_wz']]
            o.orientation_covariance[0] = -1.0                            # 방향각·가속도는 제공하지 않음
            o.linear_acceleration_covariance[0] = -1.0
            o.orientation.w = 1.0
            self.out['imu'].publish(o)

    def on_icp(self, m):
        if m.header.frame_id != 'odom' or m.child_frame_id != BASE:
            self.core._count('icp:FRAME')
            return
        t = m.twist.twist
        v = self.core.icp(ns(m.header.stamp), self.now_ns(), time.monotonic(), t.linear.x, t.linear.y, t.angular.z)
        if v:
            self.out['icp'].publish(self.odom(m.header.stamp, v))

    def tick(self):
        ok, reasons = self.core.health(time.monotonic())
        report = {'ok': ok, 'reasons': reasons, 'mode': self.core.mode, 'degenerate': self.core.degenerate, 'counts': self.core.counts}
        if self.core.mode == 'adaptive':                  # [C06 후보] 표시만. ok(출력 허용)에는 영향 없음
            report['uncertain'] = self.core.uncertainty()
        self.health_pub.publish(String(data=json.dumps(report)))
        if (ok, tuple(reasons)) != self.logged:
            self.logged = (ok, tuple(reasons))
            self.get_logger().info('ekf 입력 상태 ok=%s %s (구성 %s)' % (ok, reasons, self.core.mode))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inputs', required=True, choices=sorted(core.MODES))
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = EkfInput(args.inputs)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:                                    # 종료 신호가 컨텍스트를 먼저 닫은 뒤의 오류만 정상
        if rclpy.ok():
            raise
    finally:
        import signal
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
