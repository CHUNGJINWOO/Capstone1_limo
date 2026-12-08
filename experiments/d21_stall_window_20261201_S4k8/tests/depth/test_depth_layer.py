"""depth_layer.apply 단위 시험(ROS 없이). 실행: python3 -s -B tests/depth/test_depth_layer.py"""
import copy
import sys
import unittest
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / 'candidate/central'))
import depth_layer  # noqa: E402

# 통합 후보에서는 실험 폴더가 한 단계 얕다(Claude-05 사본은 parents[4]).
CFG = HERE.parents[3] / 'capstone_ws/src/limo_capstone/config/integrated_nav2_lidar_only_slow_params.yaml'


def params(d, key):
    return d[key][key]['ros__parameters']


class T(unittest.TestCase):
    def setUp(self):
        self.base = yaml.safe_load(CFG.read_text())
        self.orig = copy.deepcopy(self.base)

    def test_adds_layer_before_inflation_in_both(self):
        out = depth_layer.apply(self.base)
        self.assertIs(out, self.base)
        for key in ('local_costmap', 'global_costmap'):
            p = params(out, key)['plugins']
            self.assertEqual(p.index('depth_camera_layer') + 1, p.index('inflation_layer'))
            self.assertLess(p.index('obstacle_layer'), p.index('depth_camera_layer'))
            layer = params(out, key)['depth_camera_layer']
            self.assertEqual(layer['combination_method'], 1)
            self.assertTrue(layer['depth_mark']['marking'] and not layer['depth_mark']['clearing'])
            self.assertTrue(layer['depth_clear']['clearing'] and not layer['depth_clear']['marking'])
            self.assertNotIn('expected_update_rate', layer['depth_mark'])

    def test_nothing_else_changes(self):
        out = depth_layer.apply(self.base)
        for key in ('local_costmap', 'global_costmap'):
            p = params(out, key)
            p['plugins'].remove('depth_camera_layer')
            del p['depth_camera_layer']
        self.assertEqual(out, self.orig)

    def test_two_costmaps_do_not_share_objects(self):
        out = depth_layer.apply(self.base)
        a, b = (params(out, k)['depth_camera_layer'] for k in ('local_costmap', 'global_costmap'))
        self.assertIsNot(a, b)
        self.assertIsNot(a['depth_mark'], b['depth_mark'])
        self.assertNotIn('&id', yaml.safe_dump(out))          # YAML 앵커가 생기지 않아야 한다

    def test_twice_rejected_and_unchanged(self):
        depth_layer.apply(self.base)
        snap = copy.deepcopy(self.base)
        with self.assertRaises(ValueError):
            depth_layer.apply(self.base)
        self.assertEqual(self.base, snap)

    def test_partial_config_rejected_without_change(self):
        params(self.base, 'global_costmap')['plugins'] = ['static_layer']
        snap = copy.deepcopy(self.base)
        with self.assertRaises(ValueError):
            depth_layer.apply(self.base)
        self.assertEqual(self.base, snap)                      # local만 바뀐 채로 남지 않는다

    def test_bad_ranges(self):
        for mark, clear in ((2.5, 2.0), (0.1, 2.0), (2.0, 9.0)):
            with self.assertRaises(ValueError):
                depth_layer.apply(self.base, mark, clear)
        self.assertEqual(self.base, self.orig)


if __name__ == '__main__':
    unittest.main(verbosity=2)
