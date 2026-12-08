"""[D8 S2] 게이트 코어: 정지가 확인되기 전의 RESUME·START 거부와 정상 대조. ROS 노드·DDS 없음.

사용: python3 -s -B test_s2_gate_resume_start.py <candidate/ 와 tests/ 가 있는 트리>  (rclpy 불필요, 판정 코어와 기존 단위시험의 fixture만 쓴다)
11-29 fix6 p2의 게이트 시험에서 재개·시작 조건만 가져왔다. odometry 공백 처리는 이 제출에 없다.
이 시험은 탐색을 켜는 동작과 게이트 상태까지만 본다. 속도 명령·실제 움직임은 확인하지 않는다.
"""
import sys
import unittest
from pathlib import Path

TREE = Path(sys.argv.pop(1)).resolve()
sys.path[:0] = [str(TREE / 'candidate/gate'), str(TREE / 'tests')]

import test_d5_unit as u                                         # noqa: E402


def codes(actions):
    return [a[1].get('code') for a in actions if a[0] == 'event' and a[1].get('type') == 'mapping_rejected']


class ResumeNeedsConfirmedStop(unittest.TestCase):
    def setUp(self):
        self.g = u.GoalGate()
        self.t = 1.0
        self.g.update(u.state(), self.t)
        self.g.arm_request('admin', 'c1', self.t)
        self.g.update(u.state(), self.t)
        self.assertEqual(codes(self.g.mapping_op('start', self.t)), [])         # 대조: 정상 시작

    def stationary(self, seconds=1.2):
        self.t += seconds
        self.g.update(u.state(motion={'odom_age_s': 0.05, 'stationary_s': seconds}), self.t)

    def moving(self):
        self.t += 0.2
        self.g.update(u.state(motion={'odom_age_s': 0.05, 'stationary_s': 0.0}), self.t)

    def refused(self, op, code, state):
        actions = self.g.mapping_op(op, self.t)
        self.assertEqual(codes(actions), [code], (op, state))
        self.assertNotIn(('explore', True), actions)
        self.assertEqual(self.g.mapping, state)

    def test_resume_while_pause_requested_is_refused(self):
        self.g.mapping_op('pause', self.t); self.moving()
        self.refused('resume', 'NOT_PAUSED', 'PAUSE_REQUESTED')

    def test_start_cannot_bypass_an_unconfirmed_pause(self):
        self.g.mapping_op('pause', self.t); self.moving()
        self.refused('start', 'STOP_NOT_CONFIRMED', 'PAUSE_REQUESTED')

    def test_start_cannot_bypass_an_unconfirmed_stop(self):
        self.g.mapping_op('stop', self.t); self.moving()
        self.refused('start', 'STOP_NOT_CONFIRMED', 'STOP_REQUESTED')
        self.refused('resume', 'NOT_PAUSED', 'STOP_REQUESTED')

    def test_disarm_then_rearm_cannot_resume_before_stationary_evidence(self):
        self.g.disarm('OPERATOR_DISARM', self.t)
        self.assertEqual(self.g.mapping, 'PAUSE_REQUESTED')
        self.g.arm_request('admin', 'c1', self.t); self.moving()
        self.refused('resume', 'NOT_PAUSED', 'PAUSE_REQUESTED')

    def test_control_resume_after_confirmed_pause_and_start_after_confirmed_stop(self):
        self.g.mapping_op('pause', self.t); self.stationary()
        self.assertEqual(self.g.mapping, 'PAUSED')
        self.assertIn(('explore', True), self.g.mapping_op('resume', self.t))
        self.g.mapping_op('stop', self.t); self.stationary()
        self.assertEqual(self.g.mapping, 'STOPPED')
        self.assertEqual(codes(self.g.mapping_op('resume', self.t)), ['NOT_PAUSED'])
        self.assertIn(('explore', True), self.g.mapping_op('start', self.t))

    def test_control_pause_and_stop_are_always_accepted(self):
        for op in ('pause', 'stop', 'stop'):
            self.moving()
            self.assertEqual(codes(self.g.mapping_op(op, self.t)), [], op)


if __name__ == '__main__':
    unittest.main(verbosity=2)
