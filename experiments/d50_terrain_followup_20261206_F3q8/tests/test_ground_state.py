#!/usr/bin/env python3
"""[d50] 지면 상태 표현의 단위 시험(합성 점). 보간·미관측이 FREE 로 새지 않는지를 확인한다."""
import sys
import unittest
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / 'tools'))
import ground_state as G  # noqa: E402


def floor(x0, x1, z=0.0):
    gx, gy = np.meshgrid(np.arange(x0 + 0.005, x1, 0.01), np.arange(-0.245, 0.25, 0.01))
    return np.c_[gx.ravel(), gy.ravel(), np.full(gx.size, z)]


def st(*clouds):
    return G.states(*G.counts(np.vstack(clouds)))


class States(unittest.TestCase):
    def test_nothing_is_unseen_not_free(self):
        s = G.states(*G.counts(np.zeros((0, 3))))
        self.assertTrue((s == G.UNSEEN).all())
        self.assertFalse(G.free_mask(s).any())

    def test_small_gap_is_interpolated_but_never_free(self):
        s = st(floor(0.2, 0.6), floor(0.7, 1.0))
        gap = s[12:14, 5]
        self.assertTrue((gap == G.INTERP).all())
        self.assertFalse(G.free_mask(s)[12:14, 5].any())
        self.assertEqual(G.continuous(s), 0.60)
        self.assertEqual(G.continuous(s, allow=(G.DIRECT, G.INTERP)), 1.00)

    def test_long_gap_stays_unseen(self):
        s = st(floor(0.2, 0.6), floor(0.9, 1.2))
        self.assertTrue((s[12:18, 5] == G.UNSEEN).all())

    def test_gap_with_height_change_is_not_interpolated(self):
        s = st(floor(0.2, 0.6), floor(0.7, 1.0, z=0.03))
        self.assertTrue((s[12:14, 5] == G.UNSEEN).all())

    def test_below_band_is_other_not_ground(self):
        s = st(floor(0.2, 0.6), floor(0.6, 0.8, z=-0.10))
        self.assertTrue((s[12:16, 5] == G.OTHER).all())

    def test_blind_distance_matches_mount_geometry(self):
        t = G.blind_table(0.083, 0.192, 454.83, 242.05, 400)
        self.assertAlmostEqual(t[1]['nearest_floor_x_m'], 0.571, delta=0.005)


if __name__ == '__main__':
    unittest.main()
