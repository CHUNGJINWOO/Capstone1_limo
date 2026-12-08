"""[D8 S2c/R2] 요청 전에 쌓인 정지 시간만으로 PAUSED·STOPPED가 되지 않는다. 사용: test_s2c.py <candidate/·tests/ 트리>
수정 전에는 Gap 시험이 AssertionError로 실패해야 한다. 1.0 s 기준은 기존 stationary_s 기준과 같은 값이며 실차에서 확인되지 않았다."""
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
        self.still = 30.0                                            # 요청 전부터 오래 정지해 있음

    def after(self, seconds):
        self.t += seconds; self.still += seconds
        self.g.update(u.state(motion={'odom_age_s': 0.05, 'stationary_s': self.still}), self.t)
        return self.g.mapping


class Gap(Base):
    def test_pause_and_stop_are_not_confirmed_by_earlier_stillness(self):
        self.g.mapping_op('pause', self.t)
        self.assertEqual(self.after(0.01), 'PAUSE_REQUESTED')
        self.assertEqual(self.after(0.9), 'PAUSE_REQUESTED')
        self.assertEqual(self.after(0.2), 'PAUSED')
        self.g.mapping_op('stop', self.t)
        self.assertEqual(self.after(0.01), 'STOP_REQUESTED')

    def test_disarm_pause_is_not_confirmed_by_earlier_stillness(self):
        self.g.disarm('OPERATOR_DISARM', self.t)
        self.assertEqual(self.after(0.01), 'PAUSE_REQUESTED')

    def test_repeating_the_request_does_not_postpone_confirmation(self):
        self.g.mapping_op('pause', self.t); self.after(0.6)
        self.g.mapping_op('pause', self.t)
        self.assertEqual(self.after(0.5), 'PAUSED')


class Control(Base):
    def test_confirmed_after_a_full_second_of_stillness(self):
        self.g.mapping_op('stop', self.t)
        self.assertEqual(self.after(1.1), 'STOPPED')

    def test_moving_robot_is_never_confirmed(self):
        self.g.mapping_op('pause', self.t)
        self.t += 5.0; self.g.update(u.state(motion={'odom_age_s': 0.05, 'stationary_s': 0.0}), self.t)
        self.assertEqual(self.g.mapping, 'PAUSE_REQUESTED')


if __name__ == '__main__':
    unittest.main(verbosity=2)
