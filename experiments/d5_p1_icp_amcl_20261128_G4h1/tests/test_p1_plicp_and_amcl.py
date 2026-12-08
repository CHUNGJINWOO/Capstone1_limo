#!/usr/bin/env python3
"""D5 P1 단위·회귀 및 격리 ROS 2 루프백 시험.

검증 범위:
1. 90/180/360 deg 제자리 회전 시 PLICP 회전 오차 <= 0.5% 및 laser_x_offset=0.103 레버암 무왜곡
2. 좌우 반복 회전(alternating L/R) 누적 각도 오차 <= 0.5 deg
3. 특징이 부족한 평행 복도에서의 degenerate 플래그 및 공분산 상향(거짓 0.004 방지)
4. 4WD skid-steer 횡미끄럼(`dy >= 0.01 m`)에서 AMCL DifferentialMotionModel 특이점 vs OmniMotionModel 안정성
5. 격리된 ROS_LOCALHOST_ONLY / ROS_DOMAIN_ID 환경에서 `PlIcpOdomNode` 토픽 계약(`/odometry/lidar_odom`, `/diagnostics/f4_latency`) 루프백 확인
"""
from __future__ import annotations

import math
import os
import sys
import time
import unittest
from pathlib import Path
from typing import List, Tuple

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'candidate'))
sys.path.insert(0, str(ROOT / 'scripts'))

from plicp_odom_core import PlIcpConfig, PlIcpOdometryEstimator  # noqa: E402
import synthetic_icp_benchmark as sb  # noqa: E402
import amcl_motion_model_eval as am  # noqa: E402


class TestPlIcpAndAmcl(unittest.TestCase):
    def setUp(self) -> None:
        self.n_rays = 240
        self.angle_min = -math.radians(110.0)
        self.angle_max = math.radians(110.0)
        self.angles = np.linspace(self.angle_min, self.angle_max, self.n_rays)
        self.angle_inc = float(self.angles[1] - self.angles[0])

    def test_rotation_90_180_360_accuracy(self) -> None:
        est = PlIcpOdometryEstimator(PlIcpConfig(enable_imu_prior=True))
        n_steps = int(round((2.0 * math.pi) / 0.05)) + 1
        yaws: List[float] = []
        gt_yaws: List[float] = []
        rng = np.random.default_rng(7)
        for k in range(n_steps):
            t = k * 0.1
            th = 0.05 * k
            gt_yaws.append(th)
            lx = 0.103 * math.cos(th)
            ly = 0.103 * math.sin(th)
            r = sb.raycast_segments(lx, ly, th, sb.ROOM_SEGMENTS, self.angles)
            r = np.where(np.isfinite(r), r + rng.normal(0.0, 0.005, size=r.shape), r)
            res = est.step(r, t, self.angle_min, self.angle_inc, 0.08, 10.0, imu_wz=0.5)
            self.assertIsNotNone(res)
            yaws.append(res.yaw)

        est_unwrap = np.unwrap(yaws)
        for deg in (90, 180, 360):
            idx = min(int(round(math.radians(deg) / 0.05)), len(est_unwrap) - 1)
            gt_ang = gt_yaws[idx]
            err_pct = 100.0 * abs(est_unwrap[idx] - gt_ang) / gt_ang
            self.assertLess(err_pct, 0.5, f'Rotation at {deg} deg exceeded 0.5% error: {err_pct:.3f}%')

        final = est.step(
            sb.raycast_segments(
                0.103 * math.cos(gt_yaws[-1]),
                0.103 * math.sin(gt_yaws[-1]),
                gt_yaws[-1],
                sb.ROOM_SEGMENTS,
                self.angles,
            ),
            n_steps * 0.1,
            self.angle_min,
            self.angle_inc,
            0.08,
            10.0,
            imu_wz=0.0,
        )
        self.assertIsNotNone(final)
        self.assertLess(math.hypot(final.x, final.y), 0.03)

    def test_alternating_lr_rotation_symmetry(self) -> None:
        est = PlIcpOdometryEstimator(PlIcpConfig(enable_imu_prior=True))
        steps = [0.0] + [0.05] * 32 + [-0.05] * 32
        t = 0.0
        th = 0.0
        last_res = None
        for dw in steps:
            th += dw
            lx = 0.103 * math.cos(th)
            ly = 0.103 * math.sin(th)
            r = sb.raycast_segments(lx, ly, th, sb.ROOM_SEGMENTS, self.angles)
            last_res = est.step(r, t, self.angle_min, self.angle_inc, 0.08, 10.0, imu_wz=dw / 0.1)
            t += 0.1
        self.assertIsNotNone(last_res)
        self.assertLess(abs(last_res.yaw - th), math.radians(0.5))

    def test_corridor_degeneracy_raises_covariance(self) -> None:
        est = PlIcpOdometryEstimator(PlIcpConfig(enable_imu_prior=False))
        parallel_corridor = np.asarray(
            [((-30.0, -0.9), (30.0, -0.9)), ((-30.0, 0.9), (30.0, 0.9))],
            dtype=np.float64,
        )
        rng = np.random.default_rng(3)
        degen_flags: List[bool] = []
        cov_xs: List[float] = []
        for k in range(15):
            x = k * 0.05
            lx = x + 0.103
            r = sb.raycast_segments(lx, 0.0, 0.0, parallel_corridor, self.angles)
            r = np.where(np.isfinite(r), r + rng.normal(0.0, 0.004, size=r.shape), r)
            res = est.step(r, k * 0.1, self.angle_min, self.angle_inc, 0.08, 10.0)
            if k >= 1 and res is not None:
                degen_flags.append(res.degenerate)
                cov_xs.append(res.cov_x)
        self.assertTrue(any(degen_flags), 'Featureless corridor must trigger Hessian degeneracy flag')
        self.assertGreater(max(cov_xs), 0.05, 'Degenerate axis covariance must exceed fake 0.004 floor')

    def test_amcl_diff_singularity_vs_omni_stability(self) -> None:
        yaw_cur = 0.0
        skid: List[Tuple[Tuple[float, float, float], Tuple[float, float, float]]] = []
        for _ in range(10):
            lat = 0.018
            dx = -lat * math.sin(yaw_cur)
            dy = lat * math.cos(yaw_cur)
            skid.append(((0.0, 0.0, yaw_cur), (dx, dy, 0.22)))
            yaw_cur = am.wrap_angle(yaw_cur + 0.22)

        res = am.eval_deltas(skid, n_particles=800, seed=7)
        self.assertGreater(res['diff_default_a0.2']['singularity_events'], 0)
        self.assertFalse(res['diff_default_a0.2']['d5_gate_pass_single_step'])
        self.assertEqual(res['omni_tuned_low_strafe']['singularity_events'], 0)
        self.assertTrue(res['omni_tuned_low_strafe']['d5_gate_pass_single_step'])

    def test_isolated_ros2_node_contract(self) -> None:
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import Imu, LaserScan
        from std_msgs.msg import Float64MultiArray
        from plicp_odom_node import PlIcpOdomNode

        os.environ['ROS_LOCALHOST_ONLY'] = '1'
        os.environ['ROS_DOMAIN_ID'] = '94'

        rclpy.init()
        node = None
        helper = None
        try:
            node = PlIcpOdomNode()
            helper = rclpy.create_node('p1_test_harness')
            qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
            pub_scan = helper.create_publisher(LaserScan, '/scan', qos)
            pub_imu = helper.create_publisher(Imu, '/imu', qos)

            odoms: List[Odometry] = []
            diags: List[Float64MultiArray] = []
            helper.create_subscription(Odometry, '/odometry/lidar_odom', odoms.append, 10)
            helper.create_subscription(Float64MultiArray, '/diagnostics/f4_latency', diags.append, 10)

            exe = SingleThreadedExecutor()
            exe.add_node(node)
            exe.add_node(helper)

            for k in range(6):
                th = 0.05 * k
                imu_msg = Imu()
                imu_msg.header.stamp.sec = 100 + k // 10
                imu_msg.header.stamp.nanosec = (k % 10) * 100_000_000
                imu_msg.angular_velocity.z = 0.5
                pub_imu.publish(imu_msg)

                scan_msg = LaserScan()
                scan_msg.header.stamp = imu_msg.header.stamp
                scan_msg.header.frame_id = 'laser_link'
                scan_msg.angle_min = float(self.angle_min)
                scan_msg.angle_max = float(self.angle_max)
                scan_msg.angle_increment = float(self.angle_inc)
                scan_msg.range_min = 0.08
                scan_msg.range_max = 10.0
                r = sb.raycast_segments(
                    0.103 * math.cos(th),
                    0.103 * math.sin(th),
                    th,
                    sb.ROOM_SEGMENTS,
                    self.angles,
                )
                scan_msg.ranges = [float(v) for v in r]
                pub_scan.publish(scan_msg)

                deadline = time.monotonic() + 0.15
                while time.monotonic() < deadline:
                    exe.spin_once(timeout_sec=0.02)

            self.assertGreaterEqual(len(odoms), 4)
            self.assertGreaterEqual(len(diags), 4)
            self.assertEqual(len(diags[-1].data), 6)
            last_yaw = 2.0 * math.atan2(odoms[-1].pose.pose.orientation.z, odoms[-1].pose.pose.orientation.w)
            self.assertLess(abs(last_yaw - 0.25), 0.03)
        finally:
            if helper is not None:
                helper.destroy_node()
            if node is not None:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    unittest.main(verbosity=2)
