"""depth_layer.apply 단위 시험(ROS 없이). 실행: python3 -s -B tests/depth/test_depth_layer.py"""
import copy
import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / 'candidate/central'))
import depth_layer  # noqa: E402

# 통합 후보에서는 실험 폴더가 한 단계 얕다(Claude-05 사본은 parents[4]).
CFG = HERE.parents[4] / 'capstone_ws/src/limo_capstone/config/integrated_nav2_lidar_only_slow_params.yaml'


def params(d, key):
    return d[key][key]['ros__parameters']


def follow(d):
    return d['controller_server']['ros__parameters']['FollowPath']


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
        for node, name in (('bt_navigator', 'default_nav_to_pose_bt_xml'),):
            out[node]['ros__parameters'][name] = self.orig[node]['ros__parameters'][name]
        follow(out)['max_allowed_time_to_collision_up_to_carrot'] = follow(self.orig)['max_allowed_time_to_collision_up_to_carrot']
        follow(out)['lookahead_dist'] = follow(self.orig)['lookahead_dist']
        params(out, 'global_costmap')['inflation_layer'] = params(self.orig, 'global_costmap')['inflation_layer']
        for k in ('rolling_window', 'width', 'height'):
            if k in params(self.orig, 'global_costmap'):
                params(out, 'global_costmap')[k] = params(self.orig, 'global_costmap')[k]
            else:
                params(out, 'global_costmap').pop(k)
        self.assertEqual(out, self.orig)

    def test_footprint_clearing_off_and_bt_without_clear(self):
        out = depth_layer.apply(self.base)
        for key in ('local_costmap', 'global_costmap'):
            self.assertIs(params(out, key)['depth_camera_layer']['footprint_clearing_enabled'], False)
        path = out['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml']
        tags = [e.tag for e in ET.parse(path).iter()]
        self.assertEqual([x for x in tags if x.startswith('Clear')], [])
        for needed in ('BackUp', 'Wait', 'FollowPath', 'ComputePathToPose'):
            self.assertIn(needed, tags)
        self.assertNotIn('Spin', tags)

    def test_global_inflation_only_widened(self):
        out = depth_layer.apply(self.base)
        g, l = (params(out, k)['inflation_layer'] for k in ('global_costmap', 'local_costmap'))
        self.assertEqual((g['inflation_radius'], g['cost_scaling_factor']), (0.45, 4.0))
        self.assertEqual(l, params(self.orig, 'local_costmap')['inflation_layer'])
        for key in ('local_costmap', 'global_costmap'):
            self.assertEqual(params(out, key)['robot_radius'], params(self.orig, key)['robot_radius'])
        wide = copy.deepcopy(self.orig)
        params(wide, 'global_costmap')['inflation_layer'].update(inflation_radius=0.6, cost_scaling_factor=3.0)
        w = params(depth_layer.apply(wide), 'global_costmap')['inflation_layer']
        self.assertEqual((w['inflation_radius'], w['cost_scaling_factor']), (0.6, 3.0))

    def test_global_rolling_window(self):
        out = depth_layer.apply(self.base)
        g = params(out, 'global_costmap')
        self.assertEqual((g['rolling_window'], g['width'], g['height']), (True, 40, 40))
        local = params(out, 'local_costmap')
        self.assertEqual((local['rolling_window'], local['width']), (True, 4))
        big = copy.deepcopy(self.orig)
        params(big, 'global_costmap').update(width=60, height=50)
        g = params(depth_layer.apply(big), 'global_costmap')
        self.assertEqual((g['width'], g['height']), (60, 50))

    def test_follow_tighter_only(self):
        follow(self.base)['use_rotate_to_heading'] = True
        f = follow(depth_layer.apply(self.base))
        self.assertEqual((f['lookahead_dist'], f['rotate_to_heading_min_angle']), (0.3, 0.35))
        self.assertGreaterEqual(f['lookahead_dist'], 0.15 * f['max_allowed_time_to_collision_up_to_carrot'])
        for use, look, angle, want in ((True, 0.25, 0.2, (0.25, 0.2)), (False, 0.4, 0.785, (0.3, 0.785))):
            d = copy.deepcopy(self.orig)
            follow(d).update(use_rotate_to_heading=use, lookahead_dist=look, rotate_to_heading_min_angle=angle)
            g = follow(depth_layer.apply(d))
            self.assertEqual((g['lookahead_dist'], g['rotate_to_heading_min_angle']), want)

    def test_stop_horizon_only_raised(self):
        self.assertEqual(follow(depth_layer.apply(self.base))['max_allowed_time_to_collision_up_to_carrot'], 2.0)
        longer = copy.deepcopy(self.orig)
        follow(longer)['max_allowed_time_to_collision_up_to_carrot'] = 2.8
        self.assertEqual(follow(depth_layer.apply(longer))['max_allowed_time_to_collision_up_to_carrot'], 2.8)

    def test_stop_horizon_lookahead_distance(self):
        # Humble 1.1.20 isCollisionImminent의 반복 조건: 격자 한 칸씩, 예측 시간 안의 칸만 검사한다.
        def ahead(horizon, v, res=0.05):
            step, i, d = res / v, 1, 0.0
            while i * step < horizon:
                i += 1
                d += step * v
            return d
        horizon = follow(depth_layer.apply(self.base))['max_allowed_time_to_collision_up_to_carrot']
        for v in (0.08, 0.10, 0.14):
            self.assertLessEqual(ahead(1.0, v), 0.101)
            self.assertGreaterEqual(ahead(horizon, v), 0.149)

    def test_other_controller_rejected_without_change(self):
        follow(self.base)['plugin'] = 'dwb_core::DWBLocalPlanner'
        snap = copy.deepcopy(self.base)
        with self.assertRaises(ValueError):
            depth_layer.apply(self.base)
        self.assertEqual(self.base, snap)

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
