"""depth_field_check.analyse 단위 시험(ROS 없이). 실행: python3 -s -B tests/depth/test_field_check.py"""
import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'candidate/central'))
from depth_field_check import analyse  # noqa: E402


def floor(c=0.0, pitch_deg=0.0, n=4000, seed=1):
    rng = np.random.default_rng(seed)
    x, y = rng.uniform(0.4, 1.8, n), rng.uniform(-0.5, 0.5, n)
    z = c + math.tan(math.radians(pitch_deg)) * x + rng.normal(0, 0.003, n)
    return np.stack([x, y, z], axis=1)


class T(unittest.TestCase):
    def test_flat_floor(self):
        a = analyse(floor())
        self.assertLess(abs(a['floor']['height_c_m']), 0.003)
        self.assertLess(abs(a['floor']['slope_forward_deg']), 0.2)
        self.assertEqual(a['front_band_points'], 0)
        self.assertIsNone(a['front_band_nearest_x_m'])

    def test_offset_and_pitch_detected_despite_object(self):
        box = np.stack([np.full(300, 0.8), np.linspace(-0.15, 0.15, 300), np.full(300, 0.07)], axis=1)
        a = analyse(np.vstack([floor(c=-0.02, pitch_deg=1.0), box]))
        self.assertAlmostEqual(a['floor']['height_c_m'], -0.02, delta=0.006)
        self.assertAlmostEqual(a['floor']['slope_forward_deg'], 1.0, delta=0.4)
        self.assertGreaterEqual(a['front_band_points'], 300)
        self.assertAlmostEqual(a['front_band_nearest_x_m'], 0.8, delta=0.05)

    def test_too_few_points(self):
        self.assertNotIn('floor', analyse(floor(n=20)))


if __name__ == '__main__':
    unittest.main(verbosity=2)
