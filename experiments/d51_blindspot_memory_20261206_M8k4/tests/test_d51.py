#!/usr/bin/env python3
"""[d51] 합성 세상 생성기와 기하 계산의 단위 시험(이상적 입력). 센서·실차 검증이 아니다.

학습 메모: 격리 시험의 결론은 '합성 깊이 영상이 의도한 장면인가'에 달려 있으므로 그 부분을 따로 확인한다.
"""
import sys
import unittest
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / 'tools'))
import blindspot as B  # noqa: E402
import memory_trial as M  # noqa: E402
import options as O  # noqa: E402

CAM = M.Camera()


def points(boxes):
    return CAM.projector.process(CAM.render(boxes))


def box(front, h):
    return [(front, front + 0.10, -0.10, 0.10, h)]


class World(unittest.TestCase):
    def test_flat_floor_has_no_obstacle_and_clears(self):
        obstacles, clearing, _ = points([])
        self.assertEqual(len(obstacles), 0)
        self.assertGreater(len(clearing), 100)
        self.assertLess(np.abs(clearing[:, 2]).max(), 0.002)

    def test_low_box_visible_far_and_gone_near(self):
        far = points(box(0.80, 0.05))[0]
        self.assertGreater(len(far), 3)
        self.assertAlmostEqual(float(far[:, 2].max()), 0.05, delta=0.006)
        self.assertEqual(len(points(box(0.33, 0.05))[0]), 0)

    def test_no_depth_point_below_view_edge(self):
        for front in (0.30, 0.38, 0.46):
            p = points(box(front, 0.30))[0]
            floor_limit = 0.1923 - np.tan(np.radians(20.86)) * (p[:, 0] - 0.0834)
            self.assertTrue((p[:, 2] >= floor_limit - 0.006).all(), front)

    def test_laser_sees_only_above_plane(self):
        a = np.linspace(-1.0, 1.0, 101)
        self.assertFalse(np.isfinite(M.laser(box(0.5, 0.10), a)).any())
        self.assertAlmostEqual(float(np.nanmin(np.where(np.isfinite(M.laser(box(0.5, 0.20), a)), M.laser(box(0.5, 0.20), a), np.nan))), 0.5 - 0.103, delta=0.002)


class Geometry(unittest.TestCase):
    def test_leave_distance_and_min_height_agree(self):
        g = B.geometry(0.0834, 0.0299, 0.1923, 20.85, 36.0, 34.1)
        self.assertAlmostEqual(g['min_visible_height_mm']['0.40'], 71.8, delta=0.5)
        self.assertEqual(g['objects']['50mm']['depth_visible_inside_zone_m'], 0.0)
        self.assertGreater(g['objects']['100mm']['depth_visible_inside_zone_m'], 0.0)

    def test_more_tilt_sees_lower(self):
        base = O.row(454.83, 242.05, 400, 1.81, 0)['min_height_mm_at_x0.40']
        self.assertLess(O.row(454.83, 242.05, 400, 1.81, 5)['min_height_mm_at_x0.40'], base)
        self.assertLess(O.row(476.5, 196.4, 400, 2.52, 0)['min_height_mm_at_x0.40'], base)


if __name__ == '__main__':
    unittest.main()
