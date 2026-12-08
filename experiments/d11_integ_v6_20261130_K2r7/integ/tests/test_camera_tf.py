"""[Depth] 카메라 고정 TF 허용 목록(ROS 없음). 사용: python3 -s -B integ/tests/test_camera_tf.py [루트]"""
import sys
import unittest
from pathlib import Path

ROOT = Path(sys.argv.pop(1)).resolve() if len(sys.argv) > 1 and Path(sys.argv[1]).is_dir() else Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'candidate' / 'edge_link'))
from d2_staging_guard import CAMERA_FIXED_TF, StagingGuard           # noqa: E402


class CameraTf(unittest.TestCase):
    def test_real_driver_tree_one_parent_per_child(self):
        # 11-30 실차 bag의 동적 변환 5개 중 중복 부모 하나만 빠진다
        real = [('camera_link', 'camera_depth_frame'), ('camera_link', 'camera_color_frame'), ('camera_depth_frame', 'camera_color_frame'),
                ('camera_depth_frame', 'camera_depth_optical_frame'), ('camera_color_frame', 'camera_color_optical_frame')]
        kept = [p for p in real if StagingGuard.camera_fixed_tf(*p)]
        self.assertEqual(kept, [p for p in real if p != ('camera_link', 'camera_color_frame')])
        self.assertEqual(len({c for _, c in kept}), len(kept))

    def test_every_child_reaches_camera_link(self):
        for child in CAMERA_FIXED_TF:
            seen = [child]
            while seen[-1] in CAMERA_FIXED_TF:
                seen.append(CAMERA_FIXED_TF[seen[-1]])
                self.assertLess(len(seen), 6, seen)
            self.assertEqual(seen[-1], 'camera_link')

    def test_robot_pose_and_other_frames_are_not_taken(self):
        for pair in (('odom', 'base_footprint'), ('map', 'odom'), ('base_link', 'front_left_wheel_link'), ('base_link', 'camera_link'),
                     ('odom', 'camera_depth_frame'), ('camera_link', 'laser_link')):
            self.assertFalse(StagingGuard.camera_fixed_tf(*pair), pair)

    def test_dynamic_rule_unchanged(self):
        g = StagingGuard()
        self.assertTrue(g.tf_allowed('odom', 'base_footprint', False))
        self.assertFalse(g.tf_allowed('camera_link', 'camera_depth_frame', False))


if __name__ == '__main__':
    unittest.main()
