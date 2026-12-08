"""cliff_profile 합성 시험(ROS 없음). 합성 장면의 판정을 확인할 뿐, 실제 센서·Gazebo·실차의 검출 성능이 아니다.

실행: python3 -s -B test_cliff_profile.py
카메라 기하는 시뮬 모델(limo_eval_diff): base_footprint에서 (0.12, 0, 0.13), 수평 시야 1.15 rad, 320×240, 바닥 z = -0.044.
"""
import json
import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cliff_profile as cp                                           # noqa: E402
from synth_depth import box, render                                  # noqa: E402

FLOOR = -0.044
FX = 160 / math.tan(1.15 / 2)
P = cp.Params(floor_z=FLOOR)
SHAPE = (240, 320)


def camera(pitch=0.0, z=0.13, roll=0.0):
    return cp.Camera(FX, FX, 160.0, 120.0, cp.rotation_from_pitch(pitch, roll), np.array([0.12, 0.0, z]))


def floor(x0=-1.0, x1=6.0, y0=-3.0, y1=3.0, top=FLOOR, kind='solid'):
    return box(x0, x1, y0, y1, top - 1.0, top, kind)        # 속이 찬 바닥(낙차의 벽면이 보이게)


def see(boxes, cam=None, assumed=None, p=P, **kw):
    cam = cam or camera()
    return cp.observe(render(cam, SHAPE, boxes, **kw), assumed or cam, p)


class GeometryTest(unittest.TestCase):
    def test_rotation_is_right_handed_and_forward(self):
        for pitch, roll in ((0.0, 0.0), (0.3, 0.0), (0.2, 0.1)):
            r = cp.rotation_from_pitch(pitch, roll)
            np.testing.assert_allclose(r.T @ r, np.eye(3), atol=1e-12)
            self.assertAlmostEqual(float(np.linalg.det(r)), 1.0)
            self.assertAlmostEqual(float(r[:, 2][0]), math.cos(pitch))
            self.assertLess(r[:, 1][2], 0)                          # 영상 아래 = base 아래

    def test_blind_distance(self):
        r = see([floor()])
        expected = 0.12 + (0.13 - FLOOR) / math.tan(math.atan(120 / FX))
        self.assertAlmostEqual(r['blind_to_x_m'], expected, delta=0.02)


class SceneTest(unittest.TestCase):
    def check(self, r, state, *classes):
        self.assertEqual(r['state'], state, json.dumps(r)[:900])
        if classes:
            self.assertIn(r['classification'], classes, json.dumps(r)[:900])
        return r

    def test_flat_floor(self):
        r = self.check(see([floor()]), 'GROUND_OBSERVED', 'FLOOR')
        self.assertTrue(all(l['end'] == 'GROUND' for l in r['lanes']))
        self.assertIsNone(r['hazard_x_m'])

    def test_flat_floor_with_noise(self):
        for seed in range(5):
            self.check(see([floor()], noise_rel=0.005, seed=seed), 'GROUND_OBSERVED')

    def test_wall_beyond_required_range(self):
        self.check(see([floor(), box(1.6, 1.7, -2, 2, FLOOR, 1.0)]), 'GROUND_OBSERVED')

    def test_drop_with_lower_floor(self):
        for edge in (0.55, 0.65, 0.72):
            r = self.check(see([floor(x1=edge), floor(x0=edge, top=FLOOR - 0.17)]), 'CLIFF_CANDIDATE')
            self.assertLessEqual(r['hazard_x_m'], edge + 0.12, r['lanes'])
            self.assertGreaterEqual(r['hazard_x_m'], r['blind_to_x_m'] - 1e-9)

    def test_drop_into_void_is_unknown_not_safe(self):
        r = self.check(see([floor(x1=0.65)]), 'UNKNOWN', 'GROUND_LOST_AHEAD')
        self.assertTrue(all(l['ground_to_x_m'] <= 0.75 for l in r['lanes']))
        self.assertGreater(len(cp.hazard_points(r, P)), 0)

    def stairs(self, rise, run, n=8, edge=0.62):
        return [floor(x1=edge)] + [floor(x0=edge + run * i, x1=edge + run * (i + 1), top=FLOOR - rise * (i + 1)) for i in range(n)]

    def test_steep_stairs_identification_is_not_achieved(self):
        """**검출 한계(계단 식별 실패)** — 실내 계단(단 0.15, 디딤판 0.28)은 이 카메라 위치에서 계단으로 식별할 수 없다.

        처음 시험(2026-11-30 11:24·11:25, logs/offline_*)은 CLIFF_CANDIDATE를 기대해 실패했다. 아래 기하 확인이 원인을 보인다:
        계단 경사(0.54)가 모서리를 넘는 광선 기울기(약 0.35)보다 급해, **어느 화소 광선도 아랫단에 닿지 않는다**(깊이에 낮은 점이 0개).
        깊이 영상만으로는 '바닥이 사라짐'과 같아 낭떠러지·유리와 구분할 수 없다. 판정은 UNKNOWN(전진 veto)이어야 하며,
        바닥 정상(GROUND_OBSERVED)이나 계단 식별 성공으로 적지 않는다(11-17 기존 관측기의 계단 식별 FAIL과 같은 한계)."""
        cam = camera()
        depth = render(cam, SHAPE, self.stairs(0.15, 0.28))
        d, t, _, _ = cp.expected_floor(cam, SHAPE, P)
        cls, _, _ = cp.classify_rays(depth[::P.stride, ::P.stride], d, t, P)
        self.assertEqual(int((cls == cp.BELOW).sum()), 0)                      # 기하: 아랫단이 하나도 보이지 않는다
        r = cp.observe(depth, cam, P)
        self.assertEqual(r['state'], 'UNKNOWN')
        self.assertEqual(r['classification'], 'GROUND_LOST_AHEAD')
        self.assertNotIn('STAIRS', r['classification'])

    def test_shallow_descending_steps_are_cliff(self):
        r = self.check(see(self.stairs(0.07, 0.4)), 'CLIFF_CANDIDATE', 'DROP_OR_STAIRS_DOWN', 'STAIRS_DOWN', 'REFLECTIVE_OR_DROP')
        self.assertLessEqual(r['hazard_x_m'], 0.8)

    def test_ascending_stairs_two_visible_levels(self):
        steps = [floor()] + [box(0.58 + 0.16 * i, 0.58 + 0.16 * (i + 1), -1, 1, FLOOR, FLOOR + 0.065 * (i + 1)) for i in range(5)]
        r = self.check(see(steps, cam=camera(pitch=0.25)), 'UNKNOWN')
        self.assertIn(r['classification'], ('STAIRS_UP', 'RAISED_OBSTACLE_OR_STEP_UP'))
        self.assertGreaterEqual(len(r['levels_m']['raised']), 2, r['levels_m'])
        self.assertEqual(r['classification'], 'STAIRS_UP')

    def test_tall_step_or_obstacle(self):
        r = self.check(see([floor(), box(0.65, 0.9, -1, 1, FLOOR, FLOOR + 0.15)]), 'UNKNOWN', 'RAISED_OBSTACLE_OR_STEP_UP')
        self.assertAlmostEqual(r['hazard_x_m'], 0.65, delta=0.13)

    def test_obstacle_in_one_lane(self):
        r = self.check(see([floor(), box(0.6, 0.7, 0.08, 0.2, FLOOR, FLOOR + 0.12)]), 'UNKNOWN', 'RAISED_OBSTACLE_OR_STEP_UP')
        self.assertEqual([l['end'] for l in r['lanes']][1:2], ['GROUND'])

    def test_hole_in_one_lane(self):
        scene = [floor(y1=0.07), floor(x1=0.6, y0=0.07), floor(x0=0.95, y0=0.07),
                 floor(x0=0.6, x1=0.95, y0=0.07, top=FLOOR - 0.2)]
        r = self.check(see(scene), 'CLIFF_CANDIDATE')
        self.assertEqual(r['lanes'][-1]['end'], 'DROP')

    def test_glass_area_is_unknown(self):
        scene = [floor(x1=0.6), floor(x0=0.6, x1=1.2, kind='glass'), floor(x0=1.2)]
        self.check(see(scene), 'UNKNOWN', 'GROUND_LOST_AHEAD')                     # 낭떠러지와 같은 모양(구분 못 함)

    def test_mirror_floor_is_never_safe(self):
        scene = [floor(x1=0.55), floor(x0=0.55, x1=1.3, kind='mirror'), floor(x0=1.3),
                 box(1.8, 1.9, -1.5, 1.5, FLOOR, 0.8), box(-1, 3, -1.5, 1.5, 1.2, 1.25)]
        r = see(scene)
        self.assertNotEqual(r['state'], 'GROUND_OBSERVED', r)

    def test_camera_looking_up_is_insufficient_view(self):
        cam = camera(pitch=-0.5)
        self.check(see([floor()], cam=cam), 'UNKNOWN', 'INSUFFICIENT_VIEW')

    def test_all_invalid_image(self):
        for value in (np.nan, np.inf, 0.0, 50.0, -1.0):
            r = cp.observe(np.full(SHAPE, value), camera(), P)
            self.assertEqual((r['state'], r['classification']), ('UNKNOWN', 'INVALID_MEASUREMENT'), value)

    def test_calibration_error_not_reported_as_ground(self):
        true_cam = camera(z=0.13)
        for assumed in (camera(z=0.155), camera(z=0.105), camera(pitch=0.06), camera(pitch=-0.05)):
            r = see([floor()], cam=true_cam, assumed=assumed)
            self.assertNotEqual(r['state'], 'GROUND_OBSERVED', (assumed.translation, r['calibration'], r['classification']))

    def test_detection_limit_narrow_gap(self):
        """한계 기록: 낮은 카메라는 좁은 틈의 바닥을 볼 수 없다. 폭 0.05 m 틈은 바닥으로 보인다(바퀴는 빠질 수 있다)."""
        gap = [floor(x1=0.65), floor(x0=0.70), floor(x0=0.65, x1=0.70, top=FLOOR - 0.3)]
        self.assertEqual(see(gap)['state'], 'GROUND_OBSERVED')
        wide = [floor(x1=0.60), floor(x0=0.86), floor(x0=0.60, x1=0.86, top=FLOOR - 0.3)]
        self.assertEqual(see(wide)['state'], 'CLIFF_CANDIDATE')


def self_stairs(rise, run, n=8, edge=0.62):
    return [floor(x1=edge)] + [floor(x0=edge + run * i, x1=edge + run * (i + 1), top=FLOOR - rise * (i + 1)) for i in range(n)]


class OutputTest(unittest.TestCase):
    def test_hazard_points_only_for_observed_hazards(self):
        r = see([floor(x1=0.65), floor(x0=0.65, top=FLOOR - 0.2)])
        pts = cp.hazard_points(r, P)
        self.assertGreater(len(pts), 10)
        self.assertTrue(((pts[:, 0] <= 0.77) & (np.abs(pts[:, 1]) <= P.half_width + 1e-6)).all())
        self.assertEqual(len(cp.hazard_points(see([floor()]), P)), 0)
        blind = cp.observe(np.full(SHAPE, np.nan), camera(), P)
        self.assertEqual(len(cp.hazard_points(blind, P)), 0)                     # 처음부터 안 보이면 장애물 점을 만들지 않는다

    def test_sim_contract_matches_gate_rules(self):
        """기존 Gate(_on_cliff) 규칙: contract·state 집합, UNKNOWN이 아니면 유한한 source_stamp."""
        for scene, state in (([floor()], 'GROUND_OBSERVED'), ([floor(x1=0.65), floor(x0=0.65, top=FLOOR - 0.2)], 'CLIFF_CANDIDATE'),
                             ([floor(x1=0.65)], 'UNKNOWN')):
            m = cp.to_sim_contract(see(scene), 12.5)
            self.assertEqual((m['contract'], m['state']), ('cliff-observation/0-sim', state))
            self.assertEqual('source_stamp' in m, state != 'UNKNOWN')
        gate = (Path(__file__).resolve().parents[3] / 'experiments/d5_integ_v3e_20261130_S7c5/candidate/safety/stall_detector_node.py'
                ).read_text()
        self.assertIn("d.get('contract') != 'cliff-observation/0-sim'", gate)
        self.assertIn("st not in ('CLIFF_CANDIDATE', 'UNKNOWN', 'GROUND_OBSERVED')", gate)

    def test_only_floor_is_ground_and_new_class_still_vetoes(self):
        """GROUND_OBSERVED는 classification FLOOR일 때만. 새 분류(GROUND_LOST_AHEAD 등)는 Gate 계약에서도 UNKNOWN/CLIFF(전진 veto)다."""
        scenes = {'floor': [floor()], 'void': [floor(x1=0.65)], 'glass': [floor(x1=0.6), floor(x0=0.6, x1=1.2, kind='glass'), floor(x0=1.2)],
                  'steep': self_stairs(0.15, 0.28), 'drop': [floor(x1=0.65), floor(x0=0.65, top=FLOOR - 0.2)],
                  'step': [floor(), box(0.65, 0.9, -1, 1, FLOOR, FLOOR + 0.15)], 'nothing': []}
        seen = set()
        for name, scene in scenes.items():
            r = see(scene)
            seen.add(r['classification'])
            self.assertEqual(r['state'] == 'GROUND_OBSERVED', r['classification'] == 'FLOOR', (name, r['classification']))
            gate = cp.to_sim_contract(r, 1.0)
            if name != 'floor':
                self.assertIn(gate['state'], ('UNKNOWN', 'CLIFF_CANDIDATE'), (name, gate))
        self.assertIn('GROUND_LOST_AHEAD', seen)
        for value in ('GROUND_LOST_AHEAD', 'STAIRS_UP', 'CALIBRATION_SUSPECT', 'MIXED_SURFACE', 'INSUFFICIENT_VIEW'):
            fake = {'state': 'UNKNOWN', 'classification': value, 'hazard_x_m': 0.6}
            self.assertEqual(cp.to_sim_contract(fake, 1.0), {'contract': 'cliff-observation/0-sim', 'state': 'UNKNOWN', 'reason': value})

    def test_invalid_inputs_raise(self):
        for bad in (np.zeros((0, 0)), np.zeros(5)):
            with self.assertRaises(ValueError):
                cp.observe(bad, camera(), P)
        with self.assertRaises(ValueError):
            cp.Params(drop_threshold=0.01)
        with self.assertRaises(ValueError):
            cp.observe(np.ones(SHAPE), cp.Camera(0, FX, 160, 120, np.eye(3), np.zeros(3)), P)

    def test_result_is_json_serializable_and_has_no_permission(self):
        r = see([floor()])
        text = json.dumps(r)
        for word in ('permit', 'allow', 'clear_to', 'drive'):
            self.assertNotIn(word, text.lower())


if __name__ == '__main__':
    unittest.main(verbosity=2)
