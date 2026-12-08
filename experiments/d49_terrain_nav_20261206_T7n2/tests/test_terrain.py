#!/usr/bin/env python3
"""[d49] 합성(완전 평면 깊이) 단위 시험. 센서 잡음·반사가 없는 이상 조건이므로 '논리가 맞는지'만 확인한다.

사용: /usr/bin/python3 -s -B -m unittest tests/test_terrain.py   (d49 폴더에서)
"""
import sys
import unittest
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / 'terrain'))
import inject as J  # noqa: E402
import methods as M  # noqa: E402
import traversability as T  # noqa: E402

# west2 CameraInfo 를 2칸 간격으로 줄인 값, 카메라 높이 0.192 m, 아래로 2.5° (bag /tf_static)
FX, CX, CY = 454.83 / 2, 330.60 / 2, 242.05 / 2
O = np.array([0.083, 0.030, 0.192])
_v, _u = np.mgrid[0:200, 0:320].astype(float)
_body = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
_p = np.radians(2.5)
_R = np.array([[np.cos(_p), 0, np.sin(_p)], [0, 1, 0], [-np.sin(_p), 0, np.cos(_p)]]) @ _body
RAYS = np.stack([(_u - CX) / FX, (_v - CY) / FX, np.ones_like(_u)], -1) @ _R.T
FLOOR = np.where(np.isfinite(J.floor_depth(RAYS, O)), J.floor_depth(RAYS, O), 0.0)
FLOOR[FLOOR > 3.0] = 0.0


def points(z):
    ok = (z > 0.2) & (z < 3.0)
    return RAYS[ok] * z[ok, None] + O


def verdict(z, window=(0.55, 0.95)):
    m = T.ElevationMap()
    p = points(z)
    m.add(p, np.hypot(p[:, 0], p[:, 1]), 0.0)
    # 카메라 사각(로봇 바로 앞)은 한 장으로는 안 보이므로, 직전까지 평지였다고 가정한 점을 넣는다.
    gx, gy = np.meshgrid(np.arange(0.0, 0.55, 0.008), np.arange(-0.3, 0.3, 0.008))
    near = np.c_[gx.ravel(), gy.ravel(), np.zeros(gx.size)]
    m.add(near, np.full(len(near), 0.5), 1.0)
    return T.classify(m, *window)


def scene(kind, d=0.75):
    return J.inject(FLOOR, RAYS, O, kind, d, 'optimistic')[0]


class Traversability(unittest.TestCase):
    def test_flat_is_traversable(self):
        self.assertEqual(verdict(FLOOR)['class'], T.TRAVERSABLE)

    def test_tall_box_and_sill_block(self):
        for kind in ('box3', 'box5'):
            self.assertEqual(verdict(scene(kind))['class'], T.NON_TRAVERSABLE, kind)

    def test_gentle_short_ramp_is_conditional(self):
        s = np.tan(np.radians(6.0))
        p = points(FLOOR)
        m = T.ElevationMap()
        z = np.clip((p[:, 0] - 0.65) * s, 0, 0.022)
        q = p + np.c_[np.zeros(len(p)), np.zeros(len(p)), z]
        m.add(q, np.hypot(q[:, 0], q[:, 1]), 0.0)
        gx, gy = np.meshgrid(np.arange(0.0, 0.55, 0.008), np.arange(-0.3, 0.3, 0.008))
        m.add(np.c_[gx.ravel(), gy.ravel(), np.zeros(gx.size)], np.full(gx.size, 0.5), 1.0)
        self.assertEqual(T.classify(m, 0.55, 0.95)['class'], T.CONDITIONAL)

    def test_drop_is_never_traversable(self):
        for kind in ('drop5', 'drop15'):
            self.assertNotIn(verdict(scene(kind))['class'], (T.TRAVERSABLE, T.CONDITIONAL), kind)

    def test_no_data_is_unknown_not_free(self):
        self.assertEqual(T.classify(T.ElevationMap(), 0.5, 0.9)['class'], T.UNKNOWN)

    def test_hole_in_depth_is_unknown(self):
        p = points(FLOOR)
        p = p[~((p[:, 0] > 0.65) & (p[:, 0] < 0.90))]
        m = T.ElevationMap()
        m.add(p, np.hypot(p[:, 0], p[:, 1]), 0.0)
        gx, gy = np.meshgrid(np.arange(0.0, 0.55, 0.008), np.arange(-0.3, 0.3, 0.008))
        m.add(np.c_[gx.ravel(), gy.ravel(), np.zeros(gx.size)], np.full(gx.size, 0.5), 1.0)
        self.assertEqual(T.classify(m, 0.55, 0.95)['class'], T.UNKNOWN)

    def test_stale_cells_are_unknown(self):
        p = points(FLOOR)
        m = T.ElevationMap()
        m.add(p, np.hypot(p[:, 0], p[:, 1]), 30.0)
        self.assertEqual(T.classify(m, 0.55, 0.95)['class'], T.UNKNOWN)

    def test_known_limit_5mm_cable_is_not_seen(self):
        # 성공이 아니라 한계의 고정: 5 mm 선은 이 판정기에서 통과로 나온다. 바뀌면 문서를 고쳐야 한다.
        self.assertEqual(verdict(scene('cable5'))['class'], T.TRAVERSABLE)


class Methods(unittest.TestCase):
    def count(self, g):
        return int((g == M.HAZARD).sum())

    def test_flat_has_no_hazard(self):
        p = points(FLOOR)
        for g in (M.fixed(p), M.line(p), M.cell_step(p)):
            self.assertEqual(self.count(g), 0)

    def test_box5_is_hazard_in_all(self):
        p = points(scene('box5'))
        for g in (M.fixed(p), M.line(p), M.cell_step(p)):
            self.assertGreater(self.count(g), 0)

    def test_fixed_threshold_misses_24mm_step_up(self):
        self.assertEqual(self.count(M.fixed(points(scene('stepup24')))), 0)
        self.assertGreater(self.count(M.cell_step(points(scene('stepup24')))), 0)

    def test_point_methods_have_no_negative_obstacle(self):
        self.assertEqual(self.count(M.fixed(points(scene('drop15')))), 0)


if __name__ == '__main__':
    unittest.main()
