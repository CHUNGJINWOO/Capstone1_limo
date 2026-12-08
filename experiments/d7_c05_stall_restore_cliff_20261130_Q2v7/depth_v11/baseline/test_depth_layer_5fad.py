"""depth_layer.apply 단위 시험(ROS 없이). 실행: python3 -s -B tests/depth/test_depth_layer.py"""
import copy
import sys
import unittest
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / 'candidate/central'))
import depth_layer  # noqa: E402

CFG = HERE.parents[4] / 'capstone_ws/src/limo_capstone/config/integrated_nav2_lidar_only_slow_params.yaml'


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

    def test_recovery_tree_without_costmap_clear(self):
        import xml.etree.ElementTree as ET
        out = depth_layer.apply(self.base)
        path = out['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml']
        stock = Path(self.orig['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'])
        tags = lambda f: [(e.tag, tuple(sorted(e.attrib.items()))) for e in ET.parse(f).getroot().iter()]
        mine, base = tags(path), tags(stock)
        self.assertFalse([t for t, _ in mine if 'Clear' in t])
        for node in ET.parse(path).getroot().iter('RecoveryNode'):
            self.assertEqual(len(list(node)), 2)
        # 지우기(와 그것을 묶은 Sequence)와 새로 넣은 1 s 대기를 빼면 기본 트리와 같다
        strip = lambda rows: [r for r in rows if not (r[0] == 'ClearEntireCostmap' or r == ('Sequence', (('name', 'ClearingActions'),))
                                                      or r == ('Wait', (('wait_duration', '1'),)))]
        self.assertEqual(strip(mine), strip(base))

    def test_global_inflation_widened_radius_unchanged(self):
        out = depth_layer.apply(self.base)
        g, l = params(out, 'global_costmap'), params(out, 'local_costmap')
        self.assertEqual((g['inflation_layer']['inflation_radius'], g['inflation_layer']['cost_scaling_factor']), (0.45, 4.0))
        self.assertEqual(l['inflation_layer'], params(self.orig, 'local_costmap')['inflation_layer'])
        for key in ('local_costmap', 'global_costmap'):
            self.assertEqual(params(out, key)['robot_radius'], params(self.orig, key)['robot_radius'])

    def test_inflation_never_narrows(self):
        wide = copy.deepcopy(self.orig)
        params(wide, 'global_costmap')['inflation_layer'].update(inflation_radius=0.6, cost_scaling_factor=2.0)
        got = params(depth_layer.apply(wide), 'global_costmap')['inflation_layer']
        self.assertEqual((got['inflation_radius'], got['cost_scaling_factor']), (0.6, 2.0))
        del params(self.base, 'global_costmap')['inflation_layer']['inflation_radius']
        snap = copy.deepcopy(self.base)
        with self.assertRaises(ValueError):
            depth_layer.apply(self.base)
        self.assertEqual(self.base, snap)

    def test_global_costmap_is_rolling_window(self):
        out = depth_layer.apply(self.base)
        g = params(out, 'global_costmap')
        self.assertEqual((g['rolling_window'], g['width'], g['height']), (True, 40, 40))
        self.assertIsInstance(g['width'], int)

    def test_nothing_else_changes(self):
        out = depth_layer.apply(self.base)
        params(out, 'global_costmap')['inflation_layer'] = params(self.orig, 'global_costmap')['inflation_layer']
        for key in ('rolling_window', 'width', 'height'):
            self.assertNotIn(key, params(self.orig, 'global_costmap'))
            del params(out, 'global_costmap')[key]
        out['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = \
            self.orig['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml']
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
