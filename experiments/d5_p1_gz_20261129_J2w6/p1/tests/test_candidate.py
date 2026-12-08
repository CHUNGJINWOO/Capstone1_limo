"""실제 ROS 메시지 타입과 순서를 소켓·ROS 초기화 없이 확인한다."""
import sys
import time
import unittest
from pathlib import Path
from threading import Lock
from types import SimpleNamespace
from unittest.mock import Mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'candidate/localization'))

from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray
from plicp_odom_node import PlIcpOdomNode
from profiles import environment


class Candidate(unittest.TestCase):
    def test_abcd_and_o6_independence(self):
        modes = [environment(profile, 'base') for profile in 'ABCD']
        self.assertEqual([r['D5_ESTIMATOR'] for r in modes], ['f4', 'plicp', 'f4', 'plicp'])
        self.assertEqual(modes[0]['D5_AMCL_PARAMS'], modes[1]['D5_AMCL_PARAMS'])
        self.assertEqual(modes[2]['D5_AMCL_PARAMS'], modes[3]['D5_AMCL_PARAMS'])
        self.assertIn('DifferentialMotionModel', modes[0]['D5_AMCL_PARAMS'])
        self.assertIn('OmniMotionModel', modes[2]['D5_AMCL_PARAMS'])
        self.assertEqual(environment('D', 'o6')['D5_NAV_PROFILE'], 'o6')

    def test_f4_contract_and_replayed_scan_rejection(self):
        result = SimpleNamespace(x=1., y=2., yaw=0.3, vx=0.15, vy=0., wz=0.04,
                                 cov_x=0.01, cov_y=0.02, cov_yaw=0.03, degenerate=False,
                                 inliers=17, compute_ms=2.)
        node = SimpleNamespace(estimator=SimpleNamespace(step=Mock(return_value=result)), _imu_lock=Lock(),
                               _latest_imu_rx=time.monotonic(), _latest_imu_stamp=10.02, _latest_imu_wz=0.4,
                               _last_scan_ns=None, pub_odom=Mock(), pub_diag=Mock(),
                               odom_frame='odom', base_frame='base_footprint',
                               get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10_120_000_000)))
        msg = LaserScan()
        msg.header.stamp.sec = 10
        msg.header.stamp.nanosec = 30_000_000
        PlIcpOdomNode._on_scan(node, msg)
        odom = node.pub_odom.publish.call_args.args[0]
        self.assertIsInstance(odom, Odometry)
        self.assertEqual((odom.header.frame_id, odom.child_frame_id, odom.header.stamp), ('odom', 'base_footprint', msg.header.stamp))
        self.assertEqual(node.estimator.step.call_args.kwargs['imu_wz'], 0.4)
        PlIcpOdomNode._on_scan(node, msg)
        msg.header.stamp.nanosec = 1
        PlIcpOdomNode._on_scan(node, msg)
        self.assertEqual(node.estimator.step.call_count, 1)
        msg.header.stamp.nanosec = 100_000_000
        node._latest_imu_stamp = 11.
        PlIcpOdomNode._on_scan(node, msg)
        self.assertEqual(node.estimator.step.call_args.kwargs['imu_wz'], 0.0)
        diag = node.pub_diag.publish.call_args.args[0]
        self.assertIsInstance(diag, Float32MultiArray)
        for actual, expected in zip(diag.data, [2., 20., 70., 17., 0.15, 0.04]):
            self.assertAlmostEqual(actual, expected, places=5)
