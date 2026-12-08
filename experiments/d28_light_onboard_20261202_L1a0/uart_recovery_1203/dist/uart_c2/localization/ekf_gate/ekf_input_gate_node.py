#!/usr/bin/env python3
"""[Claude-06 12-02 후보] /odom·/imu → 검사 → /localization/odom_gated·/localization/imu_gated(robot_localization 입력).
[출력] /localization/status(JSON 2 Hz: 입력 건강·거부 계수·EKF 출력 유한성). 속도 명령·TF를 내지 않는다."""
import json
import math
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from slam_toolbox.srv import Pause
from std_msgs.msg import String

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ekf_input_gate_core as core                                    # noqa: E402
import validity as valid_logic                                        # noqa: E402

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
        steady = rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME)
        self.create_timer(0.5, self.tick, clock=steady)
        # [UART 복구] 위치 유효성: 입력 공백이 생기면 래치하고, SLAM이 있으면 새 측정 처리를 멈춰 지도를 지킨다.
        self.validity = valid_logic.Validity()
        self.slam_ident = None
        self.slam_paused = None            # 무효가 된 SLAM 인스턴스가 '처리 정지'로 확인됐는가(None: 해당 없음/미확인)
        self.pause_busy_until = 0.0
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', lambda _m: self.validity.initial_pose(time.monotonic()), 10)
        self.pause_cli = self.create_client(Pause, '/slam_toolbox/pause_new_measurements')
        self.param_cli = self.create_client(GetParameters, '/slam_toolbox/get_parameters')
        self.create_timer(0.1, self.watch, clock=steady)
        self.create_timer(0.5, self.find_slam, clock=steady)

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

    def find_slam(self):
        # /map 발행 endpoint의 GID가 바뀌면 SLAM이 새로 뜬 것(빈 지도)이다. map_server의 /map은 SLAM으로 치지 않는다.
        found = [bytes(i.endpoint_gid).hex() for i in self.get_publishers_info_by_topic('/map') if i.node_name == 'slam_toolbox']
        self.slam_ident = found[0] if len(found) == 1 else None

    def watch(self):
        now = time.monotonic()
        ages = {k: (None if k not in self.gate.last_rx else now - self.gate.last_rx[k]) for k in ('wheel', 'imu')}
        before = self.validity.state
        state = self.validity.step(now, ages, self.slam_ident, self.ekf_bad == 0)
        if state != before:
            text = f'localization {before} -> {state} {self.validity.reason} need={self.validity.need()}'
            if state == valid_logic.INVALID:
                self.get_logger().error(text)
                self.slam_paused = False if self.validity.slam_at_loss is not None else None
            else:
                self.get_logger().info(text)
                self.slam_paused = None
            self.publish_status()                      # 상태 변화는 곧바로 알린다
        if state == valid_logic.INVALID and self.slam_paused is False and self.slam_ident == self.validity.slam_at_loss and now >= self.pause_busy_until:
            self.pause_slam(now)

    def pause_slam(self, now):
        """slam_toolbox의 pause_new_measurements는 '뒤집기' 서비스다 → 먼저 매개변수로 지금 상태를 읽고, 안 멈췄을 때만 부른다."""
        if not (self.param_cli.service_is_ready() and self.pause_cli.service_is_ready()):
            return
        self.pause_busy_until = now + 1.0

        def on_param(f):
            res = None if f.exception() else f.result()
            if res is None or len(res.values) != 1:
                return
            if res.values[0].bool_value:
                self.slam_paused = True
                self.get_logger().warning('SLAM new measurements paused (확인)')
                self.pause_busy_until = 0.0
                self.publish_status()
                return
            self.pause_cli.call_async(Pause.Request()).add_done_callback(lambda _f: setattr(self, 'pause_busy_until', 0.0))

        self.param_cli.call_async(GetParameters.Request(names=['paused_new_measurements'])).add_done_callback(on_param)

    def tick(self):
        self.publish_status()

    def publish_status(self):
        ok, reasons = self.gate.health(time.monotonic())
        self.pub_status.publish(String(data=json.dumps({'ok': ok and self.ekf_bad == 0, 'reasons': reasons, 'ekf_nonfinite_outputs': self.ekf_bad,
                                                        'localization': self.validity.state, 'localization_reason': self.validity.reason,
                                                        'localization_need': self.validity.need(), 'localization_epoch': self.validity.epoch, 'slam_paused': self.slam_paused,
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
