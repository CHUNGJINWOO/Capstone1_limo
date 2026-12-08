#!/usr/bin/env python3
"""[d50] 합성 기준 보정과 선 적분 검출기의 단위 시험(이상적 합성). 센서 성능 검증이 아니다."""
import sys
import unittest
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / 'tools'))
import thin_eval as H  # noqa: E402
import inject_anchored as A  # noqa: E402
import inject as J  # noqa: E402
import traversability as T  # noqa: E402

FX, CX, CY = 454.83 / 2, 330.60 / 2, 242.05 / 2
O = np.array([0.083, 0.030, 0.192])
_v, _u = np.mgrid[0:200, 0:320].astype(float)
_p = np.radians(2.5)
_R = np.array([[np.cos(_p), 0, np.sin(_p)], [0, 1, 0], [-np.sin(_p), 0, np.cos(_p)]]) @ np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
RAYS = np.stack([(_u - CX) / FX, (_v - CY) / FX, np.ones_like(_u)], -1) @ _R.T


def floor_at(z):
    d = J.floor_depth(RAYS, O, z)
    return np.where(np.isfinite(d) & (d < 3.0), d, 0.0)


def heights(depth):
    ok = (depth > 0.2) & (depth < 3.0)
    return (RAYS[ok] * depth[ok, None] + O)


def elevation(p):
    m = T.ElevationMap()
    m.add(p, np.hypot(p[:, 0], p[:, 1]), 0.0)
    return m


class Anchor(unittest.TestCase):
    def test_box_height_is_relative_to_measured_floor(self):
        for offset in (-0.012, 0.015):
            base = floor_at(offset)
            out, changed, _ = A.inject(base, RAYS, O, 'box5', 0.8, 'optimistic')
            top = heights(np.where(changed, out, 0))[:, 2].max()
            self.assertAlmostEqual(top - offset, 0.05, delta=0.002, msg=str(offset))

    def test_nominal_injection_had_the_bias(self):
        base = floor_at(-0.012)
        out, changed, _ = J.inject(base, RAYS, O, 'box5', 0.8, 'optimistic')
        self.assertGreater(heights(np.where(changed, out, 0))[:, 2].max() - (-0.012), 0.058)


class Line(unittest.TestCase):
    def grid(self, wire_half_width, h):
        rng = np.random.default_rng(1)
        gx, gy = np.meshgrid(np.arange(0.4, 1.4, 0.006), np.arange(-0.3, 0.3, 0.006))
        z = rng.normal(0, 0.002, gx.size)
        on = (np.abs(gx.ravel() - 0.85) < 0.006) & (np.abs(gy.ravel()) < wire_half_width)
        z[on] += h
        return elevation(np.c_[gx.ravel(), gy.ravel(), z])

    def test_full_width_wire_raises_line_score(self):
        self.assertGreater(H.scores(self.grid(0.30, 0.012))['D3_line'] - H.scores(self.grid(0.30, 0.0))['D3_line'], 0.008)

    def test_known_limit_short_object_not_in_line_score(self):
        self.assertLess(H.scores(self.grid(0.05, 0.02))['D3_line'], 0.008)


if __name__ == '__main__':
    unittest.main()
