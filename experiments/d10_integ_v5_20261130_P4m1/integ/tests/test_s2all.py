"""[D8 S2all] 게이트 정지 우회 방지(통합 패치)의 핵심 시험. ROS·DDS 없음. 사용: test_s2all.py <candidate/·tests/ 트리> [Gap Control ...]

수정 전(V3e)에는 Gap 시험이 AssertionError로 실패하고 Control은 통과해야 한다. 노드의 on_odom은 소스에서 함수만 꺼내 실행한다
(실제 노드·토픽은 NOT_RUN). 1.0 s는 게이트의 기존 신선도 기준이며 실차에서 확인되지 않았다.
"""
import ast
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as NS

TREE = Path(sys.argv.pop(1)).resolve()
sys.path[:0] = [str(TREE / 'candidate/gate'), str(TREE / 'tests')]
import test_d5_unit as u                                         # noqa: E402


class Base(unittest.TestCase):
    def setUp(self):
        self.g = u.GoalGate(); self.t = 8.0
        self.g.update(u.state(), self.t); self.g.arm_request('admin', 'c1', self.t); self.g.update(u.state(), self.t)
        self.g.mapping_op('start', self.t)
        self.assertEqual(self.g.mapping, 'RUNNING')

    def see(self, at, age, stationary):
        self.g.update(u.state(motion={'odom_age_s': age, 'stationary_s': stationary}), at)
        return self.g.mapping

    def stopped(self):
        self.t += 1.5
        return self.see(self.t, 0.0, 1.5)


class Gap(Base):
    def test_odometry_cut_after_the_request_is_not_confirmed(self):
        self.g.mapping_op('pause', self.t)
        self.assertEqual(self.see(self.t + 1.0, 1.0, 31.0), 'PAUSE_REQUESTED')       # 요청 시각의 표본 뒤로 끊김
        self.assertEqual(self.see(self.t + 1.05, 0.95, 31.05), 'PAUSE_REQUESTED')    # 요청 직후 표본 하나뿐

    def test_stillness_from_before_the_request_does_not_count(self):
        self.g.mapping_op('stop', self.t)
        self.assertEqual(self.see(self.t + 0.01, 0.01, 30.0), 'STOP_REQUESTED')

    def test_stop_then_pause_then_resume_is_refused(self):
        self.g.mapping_op('stop', self.t)
        self.assertIn(('explore', False), self.g.mapping_op('pause', self.t))          # 끄는 방향은 받는다
        self.assertEqual(self.stopped(), 'STOPPED')
        self.assertNotIn(('explore', True), self.g.mapping_op('resume', self.t))

    def test_resume_or_start_before_confirmation_is_refused(self):
        self.g.mapping_op('pause', self.t)
        for op in ('resume', 'start'):
            self.assertNotIn(('explore', True), self.g.mapping_op(op, self.t), op)
        self.assertEqual(self.g.mapping, 'PAUSE_REQUESTED')


class Control(Base):
    def test_normal_pause_and_resume_then_stop(self):
        self.g.mapping_op('pause', self.t)
        self.assertEqual(self.stopped(), 'PAUSED')
        self.assertIn(('explore', True), self.g.mapping_op('resume', self.t))
        self.g.mapping_op('stop', self.t)
        self.assertEqual(self.stopped(), 'STOPPED')

    def test_exactly_one_observed_second_confirms(self):
        self.g.mapping_op('stop', self.t)
        self.assertEqual(self.see(self.t + 1.0, 0.0, 1.0), 'STOPPED')

    def test_missing_or_invalid_motion_values_never_confirm(self):
        self.g.mapping_op('pause', self.t)
        for age, stationary in ((0.0, 0.0), (0.0, 0.5), (math.nan, 5.0), (0.0, math.nan), (2.0, 5.0)):
            self.assertEqual(self.see(self.t + 3.0, age, stationary), 'PAUSE_REQUESTED', (age, stationary))

    def test_start_after_a_gate_restart_needs_arm(self):
        fresh = u.GoalGate(); fresh.update(u.state(), 1.0)
        actions = fresh.mapping_op('start', 1.0)
        self.assertNotIn(('explore', True), actions)
        self.assertIn('DRIVE_NOT_AUTHORIZED', str(actions))


def node_on_odom():
    """노드 소스에서 on_odom 함수만 꺼내 가짜 시계로 실행한다."""
    source = (TREE / 'candidate/gate/goal_gate_node.py').read_text()
    cls = next(n for n in ast.parse(source).body if isinstance(n, ast.ClassDef) and n.name == 'GateNode')
    func = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'on_odom')
    clock = NS(now=0.0)
    space = {'time': NS(monotonic=lambda: clock.now), 'math': math}
    exec(compile(ast.Module(body=[func], type_ignores=[]), 'on_odom', 'exec'), space)
    node = NS(odom_rx=0.0, still_since=None)

    def feed(at, speed=0.0):
        clock.now = at
        v = NS(x=speed, y=0.0); w = NS(z=0.0)
        space['on_odom'](node, NS(twist=NS(twist=NS(linear=v, angular=w))))
        return node.still_since
    return feed


class NodeGap(unittest.TestCase):
    def test_stillness_restarts_after_an_odometry_gap(self):
        feed = node_on_odom()
        feed(10.0); feed(10.5)
        self.assertEqual(feed(15.0), 15.0)                     # 4.5 s 공백 뒤에는 새로 센다


class NodeControl(unittest.TestCase):
    def test_continuous_samples_keep_the_start_and_motion_resets_it(self):
        feed = node_on_odom()
        self.assertEqual(feed(10.0), 10.0)
        self.assertEqual(feed(10.9), 10.0)
        self.assertEqual(feed(11.9), 10.0)                     # 정확히 1.0 s 간격은 공백이 아니다
        self.assertIsNone(feed(12.0, speed=0.2))
        self.assertEqual(feed(12.5), 12.5)


if __name__ == '__main__':
    unittest.main(verbosity=2)
