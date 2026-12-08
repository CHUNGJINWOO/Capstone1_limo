#!/usr/bin/env python3
"""D5 P1 독립 후보 ROS 2 노드: PLICP 오도메트리 래퍼.

기존 `lidar_scan_matcher_odom_node.py`의 토픽/메시지 계약을 유지하되,
핵심 정합 코어를 `plicp_odom_core.PlIcpOdometryEstimator`로 대체한 독립 검증용 노드다.
- 입력: `/scan` (`sensor_msgs/LaserScan`), 선택 `/imu` (`sensor_msgs/Imu`)
- 출력: `/odometry/lidar_odom` (`nav_msgs/Odometry`), `/diagnostics/f4_latency` (`std_msgs/Float32MultiArray` 6원소)

주의: `capstone_ws`의 기존 노드를 덮어쓰지 않고 `d5_p1_icp_amcl_20261128_G4h1` 격리 환경에서만 사용한다.
"""
from __future__ import annotations

import math
import threading
import time
from typing import Optional

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float32MultiArray

from plicp_odom_core import PlIcpConfig, PlIcpOdometryEstimator


class PlIcpOdomNode(Node):
    """F4 인터페이스 호환 PLICP + IMU prior ROS 2 오도메트리 노드."""

    def __init__(self) -> None:
        super().__init__('plicp_lidar_odom_candidate')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('imu_topic', '/imu')
        self.declare_parameter('output_topic', '/odometry/lidar_odom')
        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('base_frame_id', 'base_footprint')
        self.declare_parameter('laser_x_offset', 0.103)
        self.declare_parameter('enable_imu_prior', True)
        self.declare_parameter('enable_deskew', False)

        scan_topic = str(self.get_parameter('scan_topic').value)
        imu_topic = str(self.get_parameter('imu_topic').value)
        output_topic = str(self.get_parameter('output_topic').value)
        self.odom_frame = str(self.get_parameter('odom_frame_id').value)
        self.base_frame = str(self.get_parameter('base_frame_id').value)

        cfg = PlIcpConfig(
            laser_x_offset=float(self.get_parameter('laser_x_offset').value),
            enable_imu_prior=bool(self.get_parameter('enable_imu_prior').value),
            enable_deskew=bool(self.get_parameter('enable_deskew').value),
        )
        self.estimator = PlIcpOdometryEstimator(cfg)
        self._imu_lock = threading.Lock()
        self._latest_imu_wz = 0.0
        self._latest_imu_rx = 0.0
        self._latest_imu_stamp = None
        self._last_scan_ns = None

        qos_sensor = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sub_scan = self.create_subscription(LaserScan, scan_topic, self._on_scan, qos_sensor)
        self.sub_imu = self.create_subscription(Imu, imu_topic, self._on_imu, qos_sensor)
        self.pub_odom = self.create_publisher(Odometry, output_topic, 10)
        self.pub_diag = self.create_publisher(Float32MultiArray, '/diagnostics/f4_latency', 10)

    def _on_imu(self, msg: Imu) -> None:
        wz = float(msg.angular_velocity.z)
        if math.isfinite(wz):
            with self._imu_lock:
                self._latest_imu_wz = wz
                self._latest_imu_rx = time.monotonic()
                self._latest_imu_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def _on_scan(self, msg: LaserScan) -> None:
        # 복제·역순 스캔으로 추정 상태를 되감지 않는다. 시뮬레이션 시계 재설정은 새 실행으로 처리한다.
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if stamp_ns <= 0 or (self._last_scan_ns is not None and stamp_ns <= self._last_scan_ns):
            return
        scan_period_ms = 0.0 if self._last_scan_ns is None else (stamp_ns - self._last_scan_ns) / 1e6
        self._last_scan_ns = stamp_ns
        stamp_sec = stamp_ns / 1e9
        with self._imu_lock:
            imu_age = time.monotonic() - self._latest_imu_rx if self._latest_imu_rx > 0.0 else 999.0
            imu_offset = stamp_sec - self._latest_imu_stamp if self._latest_imu_stamp is not None else math.inf
            imu_wz = self._latest_imu_wz if imu_age < 0.25 and 0.0 <= imu_offset < 0.25 else 0.0

        res = self.estimator.step(
            ranges=np.asarray(msg.ranges, dtype=np.float64),
            stamp_sec=stamp_sec,
            angle_min=float(msg.angle_min),
            angle_inc=float(msg.angle_increment),
            range_min=float(msg.range_min),
            range_max=float(msg.range_max),
            imu_wz=imu_wz,
            time_increment=float(msg.time_increment),
            scan_time=float(msg.scan_time),
        )
        if res is None:
            return

        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = res.x
        odom.pose.pose.position.y = res.y
        odom.pose.pose.position.z = 0.0
        half_yaw = 0.5 * res.yaw
        odom.pose.pose.orientation.z = math.sin(half_yaw)
        odom.pose.pose.orientation.w = math.cos(half_yaw)

        odom.pose.covariance[0] = res.cov_x
        odom.pose.covariance[7] = res.cov_y
        odom.pose.covariance[35] = res.cov_yaw
        odom.twist.twist.linear.x = res.vx
        odom.twist.twist.linear.y = res.vy
        odom.twist.twist.angular.z = res.wz
        odom.twist.covariance[0] = 0.01 if not res.degenerate else 0.15
        odom.twist.covariance[7] = 0.01 if not res.degenerate else 0.15
        odom.twist.covariance[35] = 0.015 if not res.degenerate else 0.05
        self.pub_odom.publish(odom)

        # 기존 /diagnostics/f4_latency 6원소 규격 유지
        now_sec = self.get_clock().now().nanoseconds * 1e-9
        scan_age_ms = max(0.0, (now_sec - stamp_sec) * 1000.0)
        diag = Float32MultiArray()
        diag.data = [
            float(res.compute_ms),
            float(scan_age_ms),
            float(scan_period_ms),
            float(res.inliers),
            float(res.vx),
            float(res.wz),
        ]
        self.pub_diag.publish(diag)


def main(args=None) -> None:
    rclpy.init(args=args)
    node: Optional[PlIcpOdomNode] = None
    try:
        node = PlIcpOdomNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
