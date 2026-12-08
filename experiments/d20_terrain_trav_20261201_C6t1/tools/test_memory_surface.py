#!/usr/bin/env python3
"""r3 추가 기능의 단위 시험: 표면 검증, 근거리 바닥 검사, 위험 기억·시한. 사용: python3 -B -m unittest tools/test_memory_surface.py"""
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
import geometry as G                     # noqa: E402
import memory as M                       # noqa: E402
import synth                             # noqa: E402

CAM = G.default_camera(0.185, 0.04)
P = A.Params()


def frame(f, true_cam=CAM, used=CAM, p=P, seed=0):
    d, up, _ = synth.render(f, true_cam, noise=0.003, dropout=0.02, seed=seed)
    return A.analyze(d, used, p, up=up)


def region(r_cost, xs, ys, x0, x1, half):
    sel = (xs > x0) & (xs < x1)
    return r_cost[np.ix_(sel, np.abs(ys) < half)]


class Surface(unittest.TestCase):
    def test_flat_still_mostly_free(self):                 # 양성 대조: 검사가 전부를 막지 않는다
        r = frame(synth.flat)
        self.assertGreater(int((r['cost'] == A.FREE).sum()), 400)
        self.assertEqual(int((r['cost'] == A.LETHAL).sum()), 0)
        self.assertTrue(r['near_floor']['ok'])

    def test_hole_is_never_free(self):
        f = synth.scenes()['hole']['f']
        for seed in range(4):
            r = frame(f, seed=seed)
            xs, ys = A.cell_centers(P)
            self.assertEqual(int((region(r['cost'], xs, ys, 0.82, 1.03, 0.13) == A.FREE).sum()), 0, seed)

    def test_low_box_detected(self):
        r = frame(synth.scenes()['box_02']['f'])
        xs, ys = A.cell_centers(P)
        self.assertGreaterEqual(int((region(r['cost'], xs, ys, 0.80, 0.90, 0.09) == A.LETHAL).sum()), 4)


class NearGate(unittest.TestCase):
    def test_pitch_error_2deg_blocks_all_free(self):
        for dp in (-2.0, 2.0):
            r = frame(synth.flat, true_cam=G.default_camera(0.185, 0.04 + math.radians(dp)))
            self.assertEqual(int((r['cost'] == A.FREE).sum()), 0, dp)
            self.assertEqual(r['near_floor']['reason'], 'NEAR_FLOOR_MISMATCH')

    def test_height_error_2cm_blocks_all_free(self):
        for dh in (-0.02, 0.02):
            r = frame(synth.flat, true_cam=G.default_camera(0.185 + dh, 0.04))
            self.assertEqual(int((r['cost'] == A.FREE).sum()), 0, dh)

    def test_near_floor_not_visible_blocks_free(self):
        d, up, _ = synth.render(synth.flat, CAM, noise=0.003, dropout=0.02,
                                invalid_region=lambda x, y: (x > 0.4) & (x < 0.85))
        r = A.analyze(d, CAM, P, up=up)
        self.assertEqual(int((r['cost'] == A.FREE).sum()), 0)
        self.assertIn(r['near_floor']['reason'], ('NEAR_FLOOR_UNVERIFIED', 'NEAR_FLOOR_MISMATCH'))


class Memory(unittest.TestCase):
    EDGE = 0.80

    def drive(self, kind, pose_error=0.0, upto=0.5):
        """로봇이 +x로 upto 까지 접근(합성). 지형은 세계 좌표 고정, 각 자세에서 몸체 좌표로 옮겨 렌더."""
        base = synth.scenes()[kind]['f']
        mem = M.TerrainMemory(P)
        last = None
        for k, X in enumerate(np.arange(0.0, upto + 1e-9, 0.05)):
            f = lambda x, y, X=X: base(x + X, y)
            r = frame(f, seed=k)
            pose = (float(X) + pose_error * (X / max(upto, 1e-9)), 0.0, 0.0)
            self.assertTrue(mem.update(r, pose, 0.2 * k))
            last = (r, pose, 0.2 * k)
        return mem, last

    def hazard_in_blind(self, cost, xs, ys, X):
        """참 위험(세계 x>EDGE)이 몸체 x < 0.45 에 들어온 칸."""
        sel = (xs + X > self.EDGE + 0.03) & (xs + X < self.EDGE + 0.08) & (xs < 0.45)
        return cost[np.ix_(sel, np.abs(ys) < 0.09)]

    def test_drop_remembered_in_blind_zone(self):
        mem, (r, pose, t) = self.drive('drop_30')
        cost, xs, ys = mem.query(pose, t)
        h = self.hazard_in_blind(cost, xs, ys, pose[0])
        self.assertGreater(h.size, 0)
        self.assertTrue((h == A.LETHAL).all(), h)
        # 음성 대조: 기억 없이 마지막 프레임만 보면 그 칸은 위험으로 알지 못한다
        fresh = M.TerrainMemory(P)
        fresh.update(r, pose, t)
        c2, xs, ys = fresh.query(pose, t)
        self.assertEqual(int((self.hazard_in_blind(c2, xs, ys, pose[0]) == A.LETHAL).sum()), 0)

    def test_box_remembered_with_small_odom_error(self):
        mem, (r, pose, t) = self.drive('box_05', pose_error=0.03, upto=0.55)
        cost, xs, ys = mem.query(pose, t)
        h = self.hazard_in_blind(cost, xs, ys, 0.55)
        self.assertGreater(h.size, 0)
        self.assertEqual(int((h == A.FREE).sum()), 0)
        self.assertGreater(float((h == A.LETHAL).mean()), 0.8)

    def test_blind_zone_never_free(self):
        mem, (r, pose, t) = self.drive('flat')
        cost, xs, ys = mem.query(pose, t)
        self.assertEqual(int((cost[xs < P.x_min] == A.FREE).sum()), 0)
        self.assertEqual(int((cost[xs < 0.40] == A.FREE).sum()), 0)

    def test_stale_and_bad_inputs_give_no_free(self):
        mem, (r, pose, t) = self.drive('flat', upto=0.1)
        self.assertGreater(int((mem.query(pose, t)[0] == A.FREE).sum()), 100)            # 양성 대조
        self.assertEqual(int((mem.query(pose, t + 0.6)[0] == A.FREE).sum()), 0)          # 시한
        self.assertEqual(int((mem.query(pose, t - 1.0)[0] == A.FREE).sum()), 0)          # 시각 역행
        self.assertEqual(int((mem.query((pose[0] + 0.1, 0, 0), t)[0] == A.FREE).sum()), 0)   # 움직임
        self.assertEqual(int((mem.query(None, t)[0] == A.FREE).sum()), 0)
        self.assertFalse(mem.update(r, pose, t))                                          # 같은 시각
        self.assertEqual(int((mem.query(pose, t)[0] == A.FREE).sum()), 0)

    def test_invalid_frame_keeps_hazard(self):
        mem, (r, pose, t) = self.drive('drop_30')
        n = len(mem.hazard)
        self.assertFalse(mem.update(A.analyze(None, CAM, P), pose, t + 0.2))
        self.assertEqual(len(mem.hazard), n)
        cost, xs, ys = mem.query(pose, t + 5.0)                                            # 오래돼도 위험은 남는다
        self.assertGreater(int((cost == A.LETHAL).sum()), 0)
        self.assertEqual(int((cost == A.FREE).sum()), 0)


if __name__ == '__main__':
    unittest.main()
