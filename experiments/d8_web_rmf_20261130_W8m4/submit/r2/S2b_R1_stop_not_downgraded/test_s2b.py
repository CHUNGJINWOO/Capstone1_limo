"""[D8 S2b/R1] 종료 요청 중의 PAUSE가 종료를 일시 정지로 낮춰 재개를 열지 않는다. 사용: test_s2b.py <candidate/·tests/ 트리>
V3e의 동작만 쓰며, 수정 전에는 Gap 시험이 AssertionError로 실패해야 한다. RESUME의 PAUSE_REQUESTED 허용(S2의 대상)은 쓰지 않는다."""
import sys
import unittest
from pathlib import Path

TREE = Path(sys.argv.pop(1)).resolve()
sys.path[:0] = [str(TREE / 'candidate/gate'), str(TREE / 'tests')]
import test_d5_unit as u                                         # noqa: E402


class Base(unittest.TestCase):
    def setUp(self):
        self.g = u.GoalGate(); self.t = 1.0
        self.g.update(u.state(), self.t); self.g.arm_request('admin', 'c1', self.t); self.g.update(u.state(), self.t)
        self.g.mapping_op('start', self.t)
        self.assertEqual(self.g.mapping, 'RUNNING')

    def stationary(self):
        self.t += 1.5
        self.g.update(u.state(motion={'odom_age_s': 0.05, 'stationary_s': 1.5}), self.t)


class Gap(Base):
    def test_stop_then_pause_then_confirmation_must_not_allow_resume(self):
        self.g.mapping_op('stop', self.t)
        actions = self.g.mapping_op('pause', self.t)
        self.assertIn(('explore', False), actions)                     # 끄는 방향 요청은 받는다
        self.stationary()
        self.assertEqual(self.g.mapping, 'STOPPED')
        self.assertNotIn(('explore', True), self.g.mapping_op('resume', self.t))


class Control(Base):
    def test_pause_then_confirmation_allows_resume(self):
        self.g.mapping_op('pause', self.t); self.stationary()
        self.assertEqual(self.g.mapping, 'PAUSED')
        self.assertIn(('explore', True), self.g.mapping_op('resume', self.t))

    def test_pause_then_stop_ends_the_session(self):
        self.g.mapping_op('pause', self.t); self.g.mapping_op('stop', self.t); self.stationary()
        self.assertEqual(self.g.mapping, 'STOPPED')


if __name__ == '__main__':
    unittest.main(verbosity=2)
