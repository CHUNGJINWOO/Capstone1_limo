"""[d47] 평가기 단위 시험(합성 센서, numpy 만). 사용: python3 -s -B -m unittest test_path_eval"""
import math
import unittest

import numpy as np

import path_eval as P

STRAIGHT = [[0.25 * k, 0.0, 0.0] for k in range(1, 9)]
FULL = math.radians(360)


def scan(ranges_fn=None, fov=FULL, age=0.1, n=720, pose=(0.103, 0.0, 0.0)):
    inc = fov / (n - 1)
    ang = -fov / 2 + inc * np.arange(n)
    r = np.full(n, 8.0) if ranges_fn is None else np.array([ranges_fn(a) for a in ang])
    return P.Scan(age, pose, -fov / 2, inc, r)


def snap(*scans, depth=(), depth_age=0.1):
    return P.Snapshot(list(scans), np.array(depth, float).reshape(-1, 2), depth_age)


def wall(x):
    """x[m] 앞의 벽을 레이저(0.103 m 앞)에서 본 거리."""
    return lambda a: (x - 0.103) / math.cos(a) if math.cos(a) > 0.2 else 8.0


class T(unittest.TestCase):
    def test_clear_forward_valid(self):
        r = P.evaluate(STRAIGHT, snap(scan()))
        self.assertEqual(r['verdict'], 'VALID', r)

    def test_wall_rejects_collision(self):
        r = P.evaluate(STRAIGHT, snap(scan(wall(1.0))))
        self.assertEqual(r['verdict'], 'REJECT_COLLISION', r)
        self.assertIn('unobserved', r['reasons'])          # 벽 너머는 본 적 없음

    def test_short_of_wall_valid_and_clearance(self):
        r = P.evaluate([[0.25, 0, 0], [0.5, 0, 0]], snap(scan(wall(1.0))))
        self.assertEqual(r['verdict'], 'VALID', r)
        self.assertAlmostEqual(r['min_clearance_m'], 1.0 - 0.5 - 0.161, delta=0.02)

    def test_footprint_side_obstacle_missed_by_centerline(self):
        # 중심선에서 0.13 m 옆의 점: 원점-꺾은선 거리 0.22 m 검사와 차체 검사 모두 거부, 0.15 m 면 차체 검사는 통과
        self.assertEqual(P.evaluate(STRAIGHT, snap(scan(), depth=[[1.0, 0.13]]))['verdict'], 'REJECT_COLLISION')
        self.assertEqual(P.evaluate(STRAIGHT, snap(scan(), depth=[[1.0, 0.15]]))['verdict'], 'VALID')

    def test_between_waypoints_checked(self):
        r = P.evaluate([[0.7, 0, 0]], snap(scan(), depth=[[0.45, 0.0]]))
        self.assertEqual(r['verdict'], 'REJECT_COLLISION', r)

    def test_rotation_unobserved_with_220deg(self):
        turn = [[0, 0, math.radians(15 * k)] for k in range(1, 9)]
        self.assertEqual(P.evaluate(turn, snap(scan(fov=math.radians(220))))['verdict'], 'REJECT_UNOBSERVED')
        self.assertEqual(P.evaluate(turn, snap(scan()))['verdict'], 'VALID')

    def test_memory_covers_rear(self):
        turn = [[0, 0, math.radians(15)]]
        old = scan(fov=FULL, age=2.0)
        now = scan(fov=math.radians(220))
        self.assertEqual(P.evaluate(turn, snap(old, now))['verdict'], 'VALID')
        self.assertEqual(P.evaluate(turn, snap(old, now), P.Config(free_memory=0))['verdict'], 'REJECT_UNOBSERVED')

    def test_invalid_ray_is_not_free(self):
        r = P.evaluate(STRAIGHT, snap(scan(lambda a: float('nan'))))
        self.assertEqual(r['verdict'], 'REJECT_UNOBSERVED', r)

    def test_reverse_and_jump(self):
        self.assertEqual(P.evaluate([[-0.25, 0, 0]], snap(scan()))['verdict'], 'REJECT_KINEMATIC')
        self.assertEqual(P.evaluate([[1.0, 0, 0]], snap(scan()))['verdict'], 'REJECT_KINEMATIC')

    def test_sideways_becomes_turn_and_go(self):
        poses, info = P.interpolate([[0, 0.25, 0]], P.Config())
        self.assertEqual(info['turn_in_place'], 1)
        self.assertAlmostEqual(info['rotation_rad'], math.pi, delta=0.01)

    def test_stale_and_missing(self):
        self.assertEqual(P.evaluate(STRAIGHT, snap(scan(age=0.4)))['reasons'], ['scan_stale'])
        self.assertEqual(P.evaluate(STRAIGHT, snap(scan(), depth_age=0.9))['reasons'], ['depth_stale'])
        self.assertEqual(P.evaluate([[float('nan'), 0, 0]], snap(scan()))['verdict'], 'UNEVALUABLE')

    def test_start_inside_body(self):
        r = P.evaluate(STRAIGHT, snap(scan(), depth=[[0.0, 0.05]]))
        self.assertEqual(r['verdict'], 'UNEVALUABLE', r)

    def test_start_ring_point(self):
        side = [[0.0, 0.125]]                              # 차체 밖, 팽창 영역 안
        self.assertEqual(P.evaluate(STRAIGHT, snap(scan(), depth=side))['verdict'], 'VALID')
        # 앞쪽 여유 띠의 점: 전진하면 더 깊이 들어오므로 충돌. (처음 쓴 '좌전방 호' 기대는 점이 뒤로 밀려나
        # 가까워지지 않으므로 틀렸고, 첫 실행에서 실패해 고쳤다.)
        front = [[0.178, 0.0]]
        self.assertEqual(P.evaluate(STRAIGHT, snap(scan(), depth=front))['verdict'], 'REJECT_COLLISION')

    def test_no_selection_without_valid(self):
        bad = P.evaluate(STRAIGHT, snap(scan(wall(1.0))))
        stop = P.evaluate([[0, 0, 0]] * 8, snap(scan()))
        g = [P.goal_metrics(STRAIGHT, (1.0, 0)), P.goal_metrics([[0, 0, 0]], (1.0, 0))]
        self.assertEqual(stop['verdict'], 'VALID')
        self.assertIsNone(P.select([bad, stop], g))         # 충돌 거부 + 진행 없음 → 선택 없음

    def test_goal_selection(self):
        left = [[0.25 * k, 0.12 * k, math.radians(25)] for k in range(1, 5)]
        rs = [P.evaluate(w, snap(scan())) for w in (left, STRAIGHT[:4])]
        gs = [P.goal_metrics(w, (1.0, 0)) for w in (left, STRAIGHT[:4])]
        self.assertEqual(P.select(rs, gs), 1)


if __name__ == '__main__':
    unittest.main()
