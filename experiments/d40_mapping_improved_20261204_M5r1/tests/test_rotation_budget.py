"""[d40] 회전 탈출 한도 단위 시험(ROS 노드 미실행)."""
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'cand' / 'safety'))
import rotation_escape_node as R  # noqa: E402


def run(b, t0, secs, vx, wz, reason, hz=20):
    out = []
    for i in range(int(secs * hz)):
        out.append(b.apply(t0 + i / hz, vx, wz, reason))
    return out


class Budget(unittest.TestCase):
    def test_angle_limit(self):
        out = run(R.Budget(), 100.0, 20, 0.0, 0.45, 'rotation_escape')
        turned = sum(abs(w) for _, w, _ in out) / 20
        self.assertAlmostEqual(turned, 3.5, delta=0.1)
        self.assertEqual(out[-1], (0.0, 0.0, 'episode_budget'))

    def test_time_limit_for_slow_and_alternating(self):
        b, n = R.Budget(), 0
        for i in range(600):
            n += b.apply(100 + i / 20, 0.0, 0.2 if (i // 20) % 2 else -0.2, 'rotation_escape')[2] == 'rotation_escape'
        self.assertAlmostEqual(n / 20, 12.0, delta=0.2)

    def test_180_turn_fits(self):
        out = run(R.Budget(), 0.0, math.pi / 0.45, 0.0, 0.45, 'rotation_escape')
        self.assertTrue(all(r == 'rotation_escape' for _, _, r in out))

    def test_forward_resets_only_after_a_second(self):
        b = R.Budget(); run(b, 0.0, 20, 0.0, 0.45, 'rotation_escape')
        run(b, 30.0, 0.5, 0.1, 0.0, 'cm_passthrough')
        self.assertEqual(b.apply(31.0, 0.0, 0.45, 'rotation_escape')[2], 'episode_budget')
        run(b, 32.0, 1.2, 0.1, 0.0, 'cm_passthrough')
        self.assertEqual(b.apply(34.0, 0.0, 0.45, 'rotation_escape')[2], 'rotation_escape')

    def test_rotation_passthrough_does_not_reset(self):
        b = R.Budget(); run(b, 0.0, 20, 0.0, 0.45, 'rotation_escape')
        run(b, 21.0, 5, 0.0, 0.45, 'cm_passthrough')
        self.assertEqual(b.apply(27.0, 0.0, 0.45, 'rotation_escape')[2], 'episode_budget')

    def test_idle_reset_counted_from_last_real_turn(self):
        b = R.Budget(); run(b, 0.0, 30, 0.0, 0.45, 'rotation_escape')   # 막힌 뒤에도 요청이 계속 온다
        self.assertEqual(b.apply(60.0, 0.0, 0.45, 'rotation_escape')[2], 'episode_budget')
        self.assertEqual(b.apply(72.0, 0.0, 0.45, 'rotation_escape')[2], 'rotation_escape')

    def test_never_creates_motion(self):
        b = R.Budget()
        for reason in ('sweep_blocked', 'input_stale', 'scan_unusable', 'cm_not_finite'):
            self.assertEqual(b.apply(1.0, 0.0, 0.0, reason), (0.0, 0.0, reason))
        s = (0.0, 0.5, 100)
        self.assertEqual(R.decide(0.0, 0.0, 0.0, (0.0, 0.0, 0.4), (0.0, 0.1, 100), (0.0, math.inf))[2], 'sweep_blocked')


if __name__ == '__main__':
    unittest.main()
