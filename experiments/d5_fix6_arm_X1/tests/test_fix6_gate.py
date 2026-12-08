"""게이트 수정의 단위·결함 주입 시험(ROS 노드·DDS 없음, ROS 환경 source만 필요).
③ PAUSE_REQUESTED에서 RESUME(과 START 우회) 금지  ④ odometry 관측 공백 뒤 연속 정지 증거 재설정."""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

EXP = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(EXP / 'candidate/gate'), str(EXP / 'candidate/edge_link'), str(EXP / 'tests')]

import goal_gate_node as node_mod                                # noqa: E402
import test_d5_unit as u                                         # noqa: E402


def codes(actions):
    return [a[1].get('code') for a in actions if a[0] == 'event' and a[1].get('type') == 'mapping_rejected']


class ResumeNeedsConfirmedPause(unittest.TestCase):
    def setUp(self):
        self.g = u.GoalGate()
        self.t = 1.0
        self.g.update(u.state(), self.t)
        self.g.arm_request('admin', 'c1', self.t)
        self.g.update(u.state(), self.t)
        self.assertEqual(codes(self.g.mapping_op('start', self.t)), [])

    def stationary(self, seconds=1.2):
        self.t += seconds
        self.g.update(u.state(motion={'stationary_s': seconds}), self.t)

    def moving(self):
        self.t += 0.2
        self.g.update(u.state(motion={'stationary_s': 0.0}), self.t)

    def test_resume_while_pause_requested_is_refused_and_explorer_stays_off(self):
        self.g.mapping_op('pause', self.t)
        self.moving()
        self.assertEqual(self.g.mapping, 'PAUSE_REQUESTED')
        actions = self.g.mapping_op('resume', self.t)
        self.assertEqual(codes(actions), ['NOT_PAUSED'])
        self.assertNotIn(('explore', True), actions)
        self.assertEqual(self.g.mapping, 'PAUSE_REQUESTED')

    def test_start_cannot_bypass_an_unconfirmed_pause_or_stop(self):
        for op, state in (('pause', 'PAUSE_REQUESTED'), ('stop', 'STOP_REQUESTED')):
            self.g.mapping_op(op, self.t)
            actions = self.g.mapping_op('start', self.t)
            self.assertEqual(codes(actions), ['STOP_NOT_CONFIRMED'], state)
            self.assertNotIn(('explore', True), actions)
            self.assertEqual(self.g.mapping, state)

    def test_resume_after_confirmed_pause_and_start_after_confirmed_stop(self):
        self.g.mapping_op('pause', self.t)
        self.stationary()
        self.assertEqual(self.g.mapping, 'PAUSED')
        self.assertIn(('explore', True), self.g.mapping_op('resume', self.t))
        self.g.mapping_op('stop', self.t)
        self.stationary()
        self.assertEqual(self.g.mapping, 'STOPPED')
        self.assertEqual(codes(self.g.mapping_op('resume', self.t)), ['NOT_PAUSED'])
        self.assertIn(('explore', True), self.g.mapping_op('start', self.t))

    def test_disarm_then_rearm_cannot_resume_before_stationary_evidence(self):
        self.g.disarm('OPERATOR_DISARM', self.t)
        self.assertEqual(self.g.mapping, 'PAUSE_REQUESTED')
        self.g.arm_request('admin', 'c1', self.t)
        self.moving()
        self.assertEqual(codes(self.g.mapping_op('resume', self.t)), ['NOT_PAUSED'])


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def node():
    n = object.__new__(node_mod.GateNode)
    n.odom_rx, n.still_since, n.central, n.edge, n.map_grid, n.costmap = 0.0, None, None, None, None, None
    n.central_rx = n.edge_rx = 0.0
    n.localization = lambda: {'ok': False, 'reason': 'TEST', 'age_s': 1e9, 'pose': None}
    n.get_parameter = lambda name: SimpleNamespace(value=False)
    return n


def odom(vx=0.0, wz=0.0):
    vec = lambda x: SimpleNamespace(x=x, y=0.0, z=x)
    return SimpleNamespace(twist=SimpleNamespace(twist=SimpleNamespace(linear=vec(vx), angular=vec(wz))))


class OdomGapResetsStationaryEvidence(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        patcher = mock.patch.object(node_mod.time, 'monotonic', self.clock)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.n = node()

    def feed(self, seconds, step=0.05, vx=0.0):
        for _ in range(int(round(seconds / step))):
            self.clock.t += step
            self.n.on_odom(odom(vx))

    def stationary(self):
        return self.n.state()['motion']['stationary_s']

    def test_continuous_stationary_accumulates(self):
        self.feed(2.0)
        self.assertGreater(self.stationary(), 1.8)

    def test_gap_discards_earlier_evidence(self):
        self.feed(2.0)
        self.clock.t += 3.0                       # 발행 중단
        self.assertEqual(self.stationary(), 0.0)  # 공백 중
        self.n.on_odom(odom())                    # 한 번 다시 받음: 3 s 공백을 정지로 세지 않는다
        self.assertEqual(self.stationary(), 0.0)
        self.feed(0.5)
        self.assertLess(self.stationary(), 1.0)
        self.feed(0.7)
        self.assertGreaterEqual(self.stationary(), 1.0)

    def test_short_jitter_keeps_and_threshold_gap_resets(self):
        self.feed(1.5)
        self.clock.t += node_mod.ODOM_GAP_S - 0.01
        self.n.on_odom(odom())
        self.assertGreater(self.stationary(), 1.5)
        self.clock.t += node_mod.ODOM_GAP_S + 0.01
        self.n.on_odom(odom())
        self.assertEqual(self.stationary(), 0.0)

    def test_motion_and_nonfinite_speed_reset(self):
        for vx in (0.2, float('nan'), float('inf')):
            self.feed(1.5)
            self.feed(0.05, vx=vx)
            self.assertEqual(self.stationary(), 0.0, vx)

    def test_first_message_after_start_is_not_evidence_of_past_stillness(self):
        self.n.still_since = 1.0                  # 수신 이력이 없는데 남은 값
        self.n.on_odom(odom())
        self.assertEqual(self.stationary(), 0.0)

    def test_pause_is_not_confirmed_across_a_gap(self):
        g = u.GoalGate()
        g.mapping = 'PAUSE_REQUESTED'
        self.feed(0.6)
        self.clock.t += 2.0
        self.n.on_odom(odom())
        g.update(u.state(motion=self.n.state()['motion']), self.clock.t)
        self.assertEqual(g.mapping, 'PAUSE_REQUESTED')
        self.assertEqual(g.save_allowed(), 'MAPPING_NOT_PAUSED:PAUSE_REQUESTED')
        self.feed(1.1)
        g.update(u.state(motion=self.n.state()['motion']), self.clock.t)
        self.assertEqual(g.mapping, 'PAUSED')


if __name__ == '__main__':
    unittest.main(verbosity=1)
