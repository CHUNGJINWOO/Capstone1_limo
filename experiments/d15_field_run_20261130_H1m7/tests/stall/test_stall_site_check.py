"""[12-01] stall_site_check의 계산 시험(ROS 노드·bag 없음). 지연 계산과 법선 정보 비율의 알려진 답을 확인한다."""
import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'integ/field'))
import stall_site_check as S  # noqa: E402

ANG = np.linspace(math.radians(-110), math.radians(110), 244)


def speeds(values, dt=0.1):
    return [(100 + k * dt, v) for k, v in enumerate(values)]


def scan(segments, noise=0.002, seed=1):
    d = np.stack([np.cos(ANG), np.sin(ANG)], 1)
    out = np.full(ANG.size, np.inf)
    for a, b in segments:
        a = np.array(a, float)
        e = np.array(b, float) - a
        den = d[:, 0] * e[1] - d[:, 1] * e[0]
        with np.errstate(divide='ignore', invalid='ignore'):
            t = (a[0] * e[1] - a[1] * e[0]) / den
            u = (a[0] * d[:, 1] - a[1] * d[:, 0]) / den
        hit = (np.abs(den) > 1e-9) & (t > 0) & (u >= 0) & (u <= 1)
        out[hit] = np.minimum(out[hit], t[hit])
    return out + np.random.default_rng(seed).normal(0, noise, ANG.size)


def info(segments):
    return S.forward_information(scan(segments), ANG[0], ANG[1] - ANG[0], 0.1, 12.0)


class Delay(unittest.TestCase):
    def test_always_below_confirms_at_hold_time(self):
        d = S.detection_delays(speeds([0.0] * 100))
        self.assertTrue(d and all(x is not None and 1.49 <= x <= 1.61 for x in d))

    def test_always_above_never_confirms(self):
        d = S.detection_delays(speeds([0.1] * 100))
        self.assertTrue(d and all(x is None for x in d))

    def test_periodic_spike_prevents_confirmation(self):
        d = S.detection_delays(speeds(([0.0] * 12 + [0.05]) * 10))
        self.assertTrue(d and all(x is None for x in d))

    def test_early_spike_delays_confirmation(self):
        d = S.detection_delays(speeds([0.0] * 10 + [0.05] + [0.0] * 90))
        self.assertAlmostEqual(d[0], 2.6, delta=0.11)

    def test_short_tail_and_gaps_are_not_counted(self):
        self.assertEqual(S.detection_delays(speeds([0.1] * 30)), [])
        self.assertEqual(S.detection_delays(speeds([0.0] * 40, dt=1.0)), [])

    def test_speed_matches_three_sample_window(self):
        s = S.lidar_speeds([(0.0, 0.0, 0.0, 0.0), (0.1, 0.01, 0.0, 0.1), (0.2, 0.02, 0.0, 0.1), (0.3, 0.08, 0.0, 0.6)])
        self.assertAlmostEqual(s[2][1], 0.1)
        self.assertAlmostEqual(s[3][1], 0.35)


class Geometry(unittest.TestCase):
    def test_parallel_walls_have_no_forward_information(self):
        i = info([((-30, 0.9), (30, 0.9)), ((-30, -0.9), (30, -0.9))])
        self.assertLess(i[0], 0.05)

    def test_room_has_forward_information(self):
        i = info([((-1.5, -1.5), (3.0, -1.5)), ((3.0, -1.5), (3.0, 1.5)), ((3.0, 1.5), (-1.5, 1.5)), ((-1.5, 1.5), (-1.5, -1.5))])
        self.assertGreater(i[0], 0.2)

    def test_too_few_points(self):
        self.assertIsNone(info([((1.0, -0.02), (1.0, 0.02))]))


if __name__ == '__main__':
    unittest.main()
