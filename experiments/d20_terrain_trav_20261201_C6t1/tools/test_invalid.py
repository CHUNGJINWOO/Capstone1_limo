#!/usr/bin/env python3
"""입력 무효 시 '안전(FREE)'이 하나도 나오지 않는지와 중력 추정기의 거부 조건. 사용: python3 -B -m unittest tools/test_invalid.py

범위: 분석 함수와 추정기만. ROS 노드·시간 지연(stale) 판정은 이 라이브러리에 없다(감싸는 쪽의 몫, 미구현)."""
import math
import sys
import unittest
from dataclasses import replace
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'terrain'))
sys.path.insert(0, str(ROOT / 'tools'))
import analyze as A                      # noqa: E402
import calibrate as C                    # noqa: E402
import geometry as G                     # noqa: E402
import synth                             # noqa: E402

CAM = G.default_camera(0.185, 0.04)
DEPTH, UP, _ = synth.render(synth.flat, CAM, step=0.01)
P = A.Params()


class InvalidInputs(unittest.TestCase):
    def assert_no_free(self, r, reason=None):
        self.assertEqual(int((r['cost'] == A.FREE).sum()), 0)
        self.assertNotEqual(r['summary']['state'], 'GROUND_AHEAD')
        if reason:
            self.assertEqual(r['reason'], reason)

    def test_control_valid_frame_has_free_cells(self):
        r = A.analyze(DEPTH, CAM, P, up=UP)
        self.assertGreater(int((r['cost'] == A.FREE).sum()), 100)

    def test_camera_or_tf_missing(self):
        self.assert_no_free(A.analyze(DEPTH, None, P, up=UP), 'CAMERA_OR_TF_INVALID')

    def test_camera_rotation_invalid(self):
        for bad in (np.zeros((3, 3)), np.eye(3) * 2, np.full((3, 3), np.nan)):
            self.assert_no_free(A.analyze(DEPTH, replace(CAM, rotation=bad), P, up=UP), 'CAMERA_OR_TF_INVALID')

    def test_camera_translation_invalid(self):
        self.assert_no_free(A.analyze(DEPTH, replace(CAM, translation=np.array([0.0, 0.0, np.nan])), P, up=UP), 'CAMERA_OR_TF_INVALID')

    def test_depth_missing_or_wrong_shape(self):
        self.assert_no_free(A.analyze(None, CAM, P, up=UP), 'DEPTH_MISSING')
        self.assert_no_free(A.analyze(DEPTH[:200], CAM, P, up=UP), 'DEPTH_SHAPE_MISMATCH')

    def test_depth_all_invalid_or_zero(self):
        for d in (np.full(DEPTH.shape, np.nan), np.zeros(DEPTH.shape), np.full(DEPTH.shape, np.inf)):
            self.assert_no_free(A.analyze(d, CAM, P, up=UP), 'DEPTH_NO_VALID_PIXELS')

    def test_mostly_missing_depth(self):
        d = DEPTH.copy()
        d[np.random.default_rng(0).random(d.shape) < 0.995] = np.nan
        self.assert_no_free(A.analyze(d, CAM, P, up=UP))

    def test_gravity_invalid(self):
        for up in (np.array([np.nan, 0, 1]), np.zeros(3), np.array([1.0, 0, 0]), np.array([0, 0, -1.0])):
            self.assert_no_free(A.analyze(DEPTH, CAM, P, up=up), 'GRAVITY_INVALID')

    def test_no_gravity_never_free(self):
        self.assert_no_free_cells_only(A.analyze(DEPTH, CAM, P, up=None))

    def assert_no_free_cells_only(self, r):
        self.assertEqual(int((r['cost'] == A.FREE).sum()), 0)

    def test_camera_looking_up_sees_no_ground(self):
        self.assert_no_free(A.analyze(DEPTH, G.default_camera(0.185, math.radians(-40)), P, up=UP))

    def test_wrong_height_is_not_free(self):
        # 장착 높이를 15 cm 틀리게 알면 바닥이 출발 허용 오차 밖 → FREE 없음
        self.assert_no_free(A.analyze(DEPTH, G.default_camera(0.335, 0.04), P, up=UP))


class Gravity(unittest.TestCase):
    def feed(self, est, n, acc=(0, 0, 10.02), gyro=(0, 0, 0), t0=0.0, dt=0.01):
        out = None
        for k in range(n):
            out = est.update(t0 + k * dt, gyro, acc)
        return out

    def test_needs_still_period(self):
        self.assertIsNone(self.feed(G.GravityEstimator(), 30))
        self.assertIsNotNone(self.feed(G.GravityEstimator(), 80))

    def test_moving_at_start_never_initialises(self):
        self.assertIsNone(self.feed(G.GravityEstimator(), 200, gyro=(0, 0.2, 0)))
        self.assertIsNone(self.feed(G.GravityEstimator(), 200, acc=(2.0, 0, 11.0)))

    def test_gap_resets(self):
        e = G.GravityEstimator()
        self.assertIsNotNone(self.feed(e, 80))
        self.assertIsNone(e.update(5.0, (0, 0, 0), (0, 0, 10.02)))

    def test_long_disturbance_invalidates(self):
        e = G.GravityEstimator()
        self.feed(e, 80)
        self.assertIsNone(self.feed(e, 400, acc=(3.0, 0, 10.0), t0=0.80))

    def test_nan_resets(self):
        e = G.GravityEstimator()
        self.feed(e, 80)
        self.assertIsNone(e.update(0.81, (0, 0, 0), (float('nan'), 0, 10)))

    def test_tilt_tracks_gyro(self):
        e = G.GravityEstimator()
        self.feed(e, 80)
        a, up = 0.0, None
        for k in range(100):                                   # 1 s 동안 y축 0.1 rad/s 회전(앞이 아래로)
            a += 0.1 * 0.01
            up = e.update(0.80 + k * 0.01, (0, 0.1, 0), (-10.02 * math.sin(a), 0, 10.02 * math.cos(a)))
        self.assertAlmostEqual(math.atan2(-up[0], up[2]), a, delta=0.005)


class CalibrationRefusals(unittest.TestCase):
    INTR = {k: G.INTRINSICS_1127[k] for k in ('fx', 'fy', 'cx', 'cy')}

    def test_empty_frame_rejected(self):
        f = C.estimate_frame(np.full(DEPTH.shape, np.nan), self.INTR)
        self.assertFalse(f['ok'])
        r = C.combine([f] * 30, nominal=None)
        self.assertEqual((r['status'], r['adopt']), ('REJECTED', False))

    def test_never_adopts(self):
        frames = [C.estimate_frame(DEPTH, self.INTR, rng=np.random.default_rng(k)) for k in range(24)]
        r = C.combine(frames, nominal={'height': 0.185, 'pitch': 0.04, 'roll': 0.0, 'verified': True}, gravity_up=UP)
        self.assertEqual((r['status'], r['adopt']), ('CANDIDATE', False))


if __name__ == '__main__':
    unittest.main()
