"""맵핑 재개 전 위치 정합 확인(map_resume_check) 합성 시험(ROS 없음). 합성 지도·스캔의 결과이며 실제 환경 성능이 아니다."""
import math
import sys
import unittest
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / 's1_restore1_on_v3e/work/candidate/central')]
sys.path.append(str(Path(__file__).resolve().parents[3] / 'experiments/d6_map_ckpt_20261129_P2c7/tests/ros_iso'))
import map_resume_check as mrc                                        # noqa: E402

RES = 0.05


def draw(segments, w, h, origin=(-1.0, -1.0)):
    """선분 벽 → 격자(안은 자유, 벽은 점유, 바깥 테두리는 미지)."""
    c = np.full((int(h / RES), int(w / RES)), -1, dtype=np.int8)
    return c, origin


def room_map(boxes, size=(8.0, 6.0)):
    w, h = size
    nx, ny = int((w + 1.0) / RES), int((h + 1.0) / RES)
    c = np.full((ny, nx), -1, dtype=np.int8)
    ox = oy = -0.5
    xs = ox + (np.arange(nx) + 0.5) * RES
    ys = oy + (np.arange(ny) + 0.5) * RES
    X, Y = np.meshgrid(xs, ys)
    c[(X > 0) & (X < w) & (Y > 0) & (Y < h)] = 0
    segs = [(0, 0, w, 0), (w, 0, w, h), (w, h, 0, h), (0, h, 0, 0)]
    for x0, y0, x1, y1 in boxes:
        segs += [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]
        c[(X > x0) & (X < x1) & (Y > y0) & (Y < y1)] = -1
    for x0, y0, x1, y1 in segs:
        n = int(math.hypot(x1 - x0, y1 - y0) / (RES / 3)) + 2
        for t in np.linspace(0, 1, n):
            i, j = int((x0 + t * (x1 - x0) - ox) / RES), int((y0 + t * (y1 - y0) - oy) / RES)
            c[min(max(j, 0), ny - 1), min(max(i, 0), nx - 1)] = 1
    return c, (ox, oy), np.array(segs, dtype=float)


def raycast(segs, ox, oy, angles):
    d = np.stack([np.cos(angles), np.sin(angles)], axis=1)[:, None, :]
    p0 = segs[None, :, 0:2] - np.array([ox, oy])
    e = segs[None, :, 2:4] - segs[None, :, 0:2]
    den = d[..., 0] * e[..., 1] - d[..., 1] * e[..., 0]
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (p0[..., 0] * e[..., 1] - p0[..., 1] * e[..., 0]) / den
        u = (p0[..., 0] * d[..., 1] - p0[..., 1] * d[..., 0]) / den
    t = np.where((np.abs(den) > 1e-12) & (t > 1e-6) & (u >= 0) & (u <= 1), t, np.inf)
    return t.min(axis=1)


BOXES = [(1.0, 1.0, 1.8, 1.9), (5.2, 3.8, 6.0, 4.3), (6.5, 0.8, 6.9, 2.2), (2.5, 4.4, 3.1, 4.8)]
ANGLES = -math.pi + np.arange(360) * (2 * math.pi / 360)


def scan_at(segs, pose, noise=0.01, seed=0):
    x, y, yaw = pose
    lx, ly = x + 0.103 * math.cos(yaw), y + 0.103 * math.sin(yaw)
    r = raycast(segs, lx, ly, ANGLES + yaw)
    return r + np.random.default_rng(seed).normal(0, noise, r.shape)


def matcher(c, origin, ranges):
    return mrc.Matcher(c, RES, origin, ranges, -math.pi, 2 * math.pi / 360)


class AlignTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.c, cls.origin, cls.segs = room_map(BOXES)

    def run_check(self, true_pose, guess, **scan):
        return mrc.check_alignment(matcher(self.c, self.origin, scan_at(self.segs, true_pose, **scan)), guess)

    def test_good_guess_is_consistent_and_refined(self):
        for pose, offset in (((3.0, 2.5, 0.3), (0.12, -0.1, math.radians(6))), ((4.5, 1.5, 2.0), (-0.2, 0.15, -math.radians(9)))):
            guess = tuple(p + o for p, o in zip(pose, offset))
            r = self.run_check(pose, guess)
            self.assertEqual(r['verdict'], mrc.CONSISTENT, r)
            self.assertLess(math.hypot(r['best_pose'][0] - pose[0], r['best_pose'][1] - pose[1]), 0.08, r)
            self.assertTrue(r['operator_confirmation_required'])
            self.assertFalse(r['sets_pose'])

    def test_wrong_place_is_not_consistent(self):
        pose = (3.0, 2.5, 0.3)
        for guess in ((5.5, 2.0, 0.3), (3.0, 2.5, 0.3 + math.pi / 2), (1.0, 4.5, -1.0)):
            r = self.run_check(pose, guess)
            self.assertNotEqual(r['verdict'], mrc.CONSISTENT, (guess, r))

    def test_guess_outside_search_window_flagged(self):
        pose = (3.0, 2.5, 0.0)
        r = self.run_check(pose, (3.45, 2.5, 0.0))
        self.assertNotEqual(r['verdict'], mrc.CONSISTENT, r)

    def test_symmetric_corridor_is_ambiguous(self):
        c, origin, segs = room_map([], size=(8.0, 1.2))              # 특징 없는 긴 복도
        pose = (4.0, 0.6, 0.0)
        m = mrc.Matcher(c, RES, origin, scan_at(segs, pose), -math.pi, 2 * math.pi / 360, mrc.AlignParams(max_range=2.0))
        r = mrc.check_alignment(m, pose)
        self.assertEqual(r['verdict'], mrc.AMBIGUOUS, r)

    def test_insufficient_inputs(self):
        m = matcher(self.c, self.origin, np.full(360, np.inf))
        self.assertEqual(mrc.check_alignment(m, (3.0, 2.5, 0.0))['verdict'], mrc.INSUFFICIENT)
        unknown = np.full_like(self.c, -1)
        r = mrc.check_alignment(matcher(unknown, self.origin, scan_at(self.segs, (3.0, 2.5, 0.0))), (3.0, 2.5, 0.0))
        self.assertEqual(r['verdict'], mrc.INSUFFICIENT, r)

    def test_changed_environment_not_consistent(self):
        """저장 뒤 가구 대부분이 옮겨졌으면(스캔과 지도가 다름) 일치로 판정하지 않는다."""
        _, _, moved = room_map([(3.6, 1.4, 4.4, 2.2), (1.2, 3.4, 2.2, 4.0), (4.6, 2.9, 5.2, 3.4), (2.0, 0.6, 2.6, 1.0),
                                (4.0, 3.6, 4.6, 4.4)])
        pose = (3.0, 2.7, 0.2)
        r = mrc.check_alignment(matcher(self.c, self.origin, scan_at(moved, pose)), pose)
        self.assertNotEqual(r['verdict'], mrc.CONSISTENT, r)


if __name__ == '__main__':
    unittest.main(verbosity=2)
