"""[P0] 시한이 지난 arm 요청은 안전 조건이 회복돼도 승인되지 않는다 (2026-11-29, Claude-05 지적, Claude-03 수정).

무엇이 문제였나: arm 요청은 조건이 갖춰질 때까지 최대 arm_timeout(3.0 s) '대기'한다. 수정 전 코드는 대기 요청을 처리할 때
**성공 판정을 시한 검사보다 먼저** 해서, 상태 갱신이 한동안 없었다가 문제가 풀린 상태가 처음 들어오면 시한이 지난 요청이 승인됐다.
운영자가 오래전에 누른 승인이 지금의 주행 권한이 되는 것이므로 '자동 재개 방지' 계약에 어긋난다.

시한 경계(기존 계약 유지): 경과 시간 <= arm_timeout 이면 유효, **초과**하면 만료. 시각은 이진 부동소수로 정확히 표현되는
1.0과 4.0을 써서 '정확한 시한'을 확정적으로 만들고, 직전·직후는 math.nextafter로 만든다.
검증 수준 'unit'(ROS 없음). 실행: python3 -s -B tests/test_gate_arm_expiry.py
"""
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_d5_unit import GoalGate, req, result_of, safety, state   # noqa: E402  (정상 증거를 담은 같은 시험 입력)
from goal_gate_core import Policy, edge_problem                    # noqa: E402

T0 = 1.0
TIMEOUT = Policy().arm_timeout
DEADLINE = T0 + TIMEOUT


def latched():
    """Edge Safety Gate가 래치한 상태(요청은 받아지지만 승인 조건이 아니다)."""
    return state(edge={'safety': safety(fault_latched=True)})


def held():
    """명령 세션이 아직 준비되지 않은 상태(HOLD)."""
    return state(edge={'binder': 'HOLD'})


def arm_events(actions):
    return [(a[1]['type'], a[1]['code']) for a in actions if a[0] == 'event' and a[1].get('type') in ('armed', 'arm_rejected')]


class ArmExpiryTest(unittest.TestCase):
    def pending(self, blocked):
        g = GoalGate()
        g.update(blocked, T0)
        a = g.arm_request('admin', 'c1', T0)
        # 대기 상태가 만들어지지 않았다면 이 시험은 성립하지 않는다(통과로 세지 않는다).
        self.assertEqual((g.arm, g.arm_pending, arm_events(a)), (None, ('admin', T0), []), g.last_reject)
        return g

    def assert_expired(self, g, actions, code='ARM_REQUEST_EXPIRED'):
        self.assertIsNone(g.arm, '만료된 요청이 승인됐다')
        self.assertIsNone(g.arm_pending)
        self.assertEqual(arm_events(actions), [('arm_rejected', code)])
        self.assertEqual(g.last_reject, 'ARM_FAILED:' + code)
        self.assertFalse(g.authority()['authorize'])

    def test_fixture_deadline_is_exact(self):
        self.assertEqual((DEADLINE - T0, math.nextafter(DEADLINE, math.inf) - T0 > TIMEOUT,
                          math.nextafter(DEADLINE, 0.0) - T0 < TIMEOUT), (TIMEOUT, True, True))

    def test_healthy_request_is_approved_immediately(self):
        g = GoalGate()
        g.update(state(), T0)
        self.assertEqual(arm_events(g.arm_request('admin', 'c1', T0)), [('armed', 'OK')])

    def test_recovery_just_before_deadline_arms(self):
        for now in (DEADLINE - 0.001, math.nextafter(DEADLINE, 0.0)):
            g = self.pending(latched())
            self.assertEqual(arm_events(g.update(state(), now)), [('armed', 'OK')], now)

    def test_recovery_exactly_at_deadline_arms(self):
        """경계는 '초과'에서 만료(기존 계약). 이 값을 바꾸려면 이 시험을 함께 바꾼다."""
        g = self.pending(latched())
        self.assertEqual(arm_events(g.update(state(), DEADLINE)), [('armed', 'OK')])

    def test_recovery_just_after_deadline_is_rejected(self):
        for now in (math.nextafter(DEADLINE, math.inf), DEADLINE + 0.001, DEADLINE + 0.05):
            g = self.pending(latched())
            self.assert_expired(g, g.update(state(), now))

    def test_delayed_update_after_long_gap_is_rejected(self):
        for blocked in (latched(), held()):
            g = self.pending(blocked)
            self.assert_expired(g, g.update(state(), T0 + 60.0))       # 그동안 갱신이 한 번도 없었다

    def test_delayed_update_with_latch_still_present_keeps_the_reason(self):
        g = self.pending(latched())
        code = edge_problem(latched(), g.p, approval=True)
        self.assertTrue(code and code.startswith('EDGE_SAFETY_BLOCKED'), code)
        self.assert_expired(g, g.update(latched(), T0 + 60.0), code)

    def test_still_blocked_exactly_at_deadline_stays_pending_then_expires(self):
        g = self.pending(latched())
        self.assertEqual((arm_events(g.update(latched(), DEADLINE)), g.arm_pending), ([], ('admin', T0)))
        code = edge_problem(latched(), g.p, approval=True)
        self.assert_expired(g, g.update(latched(), math.nextafter(DEADLINE, math.inf)), code)

    def test_expired_request_never_arms_later_and_no_motion_is_accepted(self):
        g = self.pending(latched())
        g.update(state(), T0 + 10.0)
        for step in range(1, 40):
            actions = g.update(state(), T0 + 10.0 + step * 0.05)
            self.assertEqual((g.arm, arm_events(actions)), (None, []))
        self.assertEqual(result_of(g.request(req(), T0 + 13.0)), ('REJECTED', 'DRIVE_NOT_AUTHORIZED:NOT_ARMED'))
        self.assertFalse(g.authority()['authorize'])

    def test_new_request_after_expiry_is_judged_from_its_own_time(self):
        g = self.pending(latched())
        g.update(state(), T0 + 10.0)
        self.assertEqual(arm_events(g.arm_request('admin', 'c1', T0 + 10.0)), [('armed', 'OK')])

    def test_repeated_request_restarts_the_window_only_by_operator_action(self):
        g = self.pending(latched())
        g.arm_request('admin', 'c1', T0 + 2.0)                          # 운영자의 새 요청: 새 시한
        self.assertEqual(g.arm_pending, ('admin', T0 + 2.0))
        self.assertEqual(arm_events(g.update(state(), T0 + 4.5)), [('armed', 'OK')])

    def test_disarm_still_cancels_a_pending_request(self):
        g = self.pending(latched())
        g.disarm('OPERATOR', T0 + 0.5)
        self.assertEqual((g.arm_pending, arm_events(g.update(state(), T0 + 1.0)), g.arm), (None, [], None))

    def test_approved_arm_is_not_expired_by_the_request_deadline(self):
        """시한은 '대기 요청'에만 적용한다. 승인된 arm의 지속 조건은 바뀌지 않는다."""
        g = GoalGate()
        g.update(state(), T0)
        g.arm_request('admin', 'c1', T0)
        g.update(state(), T0 + 100.0)
        self.assertIsNotNone(g.arm)


if __name__ == '__main__':
    unittest.main(verbosity=2)
