"""[단위] 합성 방에서 후보 분류와 선택 뒤 재검증. 실행: run_unit.sh (ROS source 필요, 노드는 띄우지 않음)."""
import importlib, math, os, sys
from pathlib import Path
import unittest
HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / 'bundle/web/bundle5/agent/limo_robot_agent')]
from limo_robot_agent.autoloc import Localizer
from limo_robot_agent.verify import STRICT, sensor_proves, classify, verify_one, near, PICK_NEAR
import worlds


def world(name):
    os.environ['WORLD'] = name
    import mock_world
    return importlib.reload(mock_world)


def run(name, pose, map_world=None, n=3):
    MW = world(map_world or name)
    L = worlds.localizer(Localizer, MW, STRICT)
    MW = world(name)
    out = []
    for k in range(n):
        r, a0, inc = worlds.scan(MW, *pose, seed=k)
        out.append(L.locate(r, a0, inc, 0.1, 10.0))
    return out


P = lambda x, y, yaw: dict(x=x, y=y, yaw=yaw)
TWIN = P(4.5, 2.8, 0.3 - math.pi)


class T(unittest.TestCase):
    def test_asymmetric_room_is_unique(self):
        res = run('A', (1.0, 1.0, 0.3)); st, why, c = classify(res)
        self.assertEqual(st, 'UNIQUE', why); self.assertTrue(near(c[0], P(1.0, 1.0, 0.3), (0.15, 0.1)), c)
        self.assertTrue(verify_one(res[0], P(1.0, 1.0, 0.3), 'auto', None)[0])

    def test_symmetric_room_offers_both(self):
        res = run('SYM', (1.5, 1.2, 0.3)); st, why, c = classify(res)
        self.assertEqual(st, 'SELECT', (why, c))
        self.assertTrue(any(near(k, P(1.5, 1.2, 0.3), PICK_NEAR) for k in c), c); self.assertTrue(any(near(k, TWIN, PICK_NEAR) for k in c), c)
        self.assertFalse(verify_one(res[0], P(1.5, 1.2, 0.3), 'auto', None)[0])

    def test_pick_correct_candidate_passes(self):
        res = run('SYM', (1.5, 1.2, 0.3)); me = P(1.5, 1.2, 0.3)
        ok, why = verify_one(res[0], me, 'candidate', me); self.assertTrue(ok, why)

    def test_limit_wrong_twin_passes(self):
        """한계의 기록: 똑같이 보이는 쌍둥이 위치의 오선택은 정지 스캔 재검증이 잡지 못한다."""
        res = run('SYM', (1.5, 1.2, 0.3))
        self.assertTrue(verify_one(res[0], TWIN, 'candidate', TWIN)[0])

    def test_only_strict_unique_proves_a_position(self):
        self.assertFalse(any(sensor_proves(r, P(1.5, 1.2, 0.3)) for r in run('SYM', (1.5, 1.2, 0.3))))
        res = run('A', (1.0, 1.0, 0.3))
        self.assertTrue(all(sensor_proves(r, P(1.0, 1.0, 0.3)) for r in res))
        self.assertFalse(sensor_proves(res[0], P(3.0, 1.0, 0.3)))
        self.assertFalse(any(sensor_proves(r, P(1.0, 1.0, 0.3)) for r in run('A', (1.0, 1.0, 0.3), map_world='SYM')))

    def test_wrong_pose_that_contradicts_scan_fails(self):
        res = run('SYM', (1.5, 1.2, 0.3)); bad = P(3.0, 2.0, 1.5)
        self.assertFalse(verify_one(res[0], bad, 'manual', bad)[0])

    def test_amcl_moved_away_from_choice_fails(self):
        res = run('SYM', (1.5, 1.2, 0.3))
        self.assertFalse(verify_one(res[0], P(1.5, 1.2, 0.3), 'candidate', TWIN)[0])

    def test_corridor_gives_no_candidates(self):
        res = run('COR', (14.0, 0.9, 0.0)); st, why, c = classify(res)
        self.assertIn(st, ('CORRIDOR', 'NONE', 'TOO_MANY'), (why, c)); self.assertEqual(c, [])
        me = P(14.0, 0.9, 0.0); self.assertFalse(verify_one(res[0], me, 'manual', me)[0])

    def test_wrong_map_not_unique(self):
        res = run('A', (1.0, 1.0, 0.3), map_world='SYM'); st, why, c = classify(res)
        self.assertNotEqual(st, 'UNIQUE', (why, c))


if __name__ == '__main__':
    unittest.main()
