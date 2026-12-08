"""[P1] 대기 arm의 요청·세대 결속과 edge_open 준비 상태 회수 (2026-11-29, Claude-03).

무엇이 문제였나: 대기 arm은 요청한 순간의 세대에 묶이지 않아, 3 s 안에 LIMO 부팅·고장 epoch·Safety Gate·Watchdog·시계 세션·Central
세션이 바뀌고 조건이 정상이면 **새 세대**로 승인될 수 있었다. 또 요청이 만료돼도 그 요청이 시작한 Edge 세션 준비는 남았다.
바꾼 계약
  - 요청마다 ID와 요청 시점 identity()를 저장하고, 승인 판정에서 다르면 ARM_REQUEST_GENERATION_CHANGED로 버린다(알 수 없게 된 값 포함).
  - 새 요청은 앞 요청을 대체한다. 앞 요청 ID로는 승인도 회수도 되지 않는다.
  - 만료·세대 변경·해제 때 그 요청이 연 세션의 회수를 요청한다. 결속기는 무장 명령을 보내기 전에만 닫는다. 이미 무장한 세션은 닫으면
    LIMO가 래치하므로 0 속도 상태로 두며, 이동에는 새 승인이 필요하다. 승인이 쓰는 세션은 건드리지 않는다.
  - 시간 경계(경과 <= 3.0 s 유효)와 기존 승인·래치·자동 재개 방지 계약은 그대로다.
검증 수준 'unit'(ROS 통신 없음). 실행: python3 -s -B tests/test_gate_arm_binding.py
"""
import random
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_d5_unit import FakeEdge, GoalGate, evidence, kinds, req, result_of, safety, state, watchdog   # noqa: E402
from d5_command_binder import ACTIVE, ARMING, HOLD, OPENING, STANDBY, CommandBinder, Config                # noqa: E402
from goal_gate_core import identity                                                                    # noqa: E402

T0 = 100.0


def latched():
    return state(edge={'safety': safety(fault_latched=True)})


def held(binder='HOLD'):
    return state(edge={'binder': binder, 'binder_reason': 'NOT_OPENED'})


def events(actions, *types):
    return [a[1] for a in actions if a[0] == 'event' and a[1].get('type') in (types or ('armed', 'arm_rejected', 'arm_superseded'))]


def codes(actions):
    return [(e['type'], e.get('code')) for e in events(actions)]


# 세대 하나만 바꾼 '정상' 상태들(바뀐 것 말고는 모두 승인 가능한 상태)
CHANGED = {
    'central_session': lambda: state(central={'session': 'c2'}),
    'edge_boot': lambda: state(central={'edge_boot': '8'},                    # 새 부팅의 증거도 함께 새 부팅 값이어야 '정상'이다
                               edge={'boot_id': '8', 'edge_gate_watch': {**evidence()['edge_gate_watch'], 'edge_boot_id': '8'}}),
    'edge_session': lambda: state(central={'edge_session': ['edge-8', 1]}),
    'edge_session_epoch': lambda: state(central={'edge_session': ['edge-7', 2]}),
    'edge_fault_epoch': lambda: state(edge={'fault_epoch': 4}),
    'watchdog_boot': lambda: state(edge={'watchdog': watchdog(boot_id='wd2')}),
    'watchdog_trips': lambda: state(edge={'watchdog': watchdog(trips=1)}),
    'safety_boot': lambda: state(edge={'safety': safety(boot_id='sg2')}),
    'safety_fault_epoch': lambda: state(edge={'safety': safety(fault_epoch=2)}),
    'clock_session': lambda: state(edge={'declared': {**evidence()['declared'], 'session_id': 'ck2'}}),
}


class ArmBindingTest(unittest.TestCase):
    def pending(self, blocked):
        g = GoalGate()
        g.update(blocked, T0)
        a = g.arm_request('admin', 'c1', T0)
        self.assertEqual((g.arm, g.arm_pending), (None, ('admin', T0)), g.last_reject)
        return g, a

    def test_each_changed_state_really_changes_identity_and_is_otherwise_healthy(self):
        for name, make in CHANGED.items():
            self.assertNotEqual(identity(make()), identity(state()), name)
            g = GoalGate()
            g.update(make(), T0)
            sid = make()['central']['session']
            self.assertEqual(codes(g.arm_request('admin', sid, T0)), [('armed', 'OK')], name)   # 시험 전제: 그 세대로 새 요청은 승인된다

    def test_generation_change_during_pending_discards_the_request(self):
        for name, make in CHANGED.items():
            g, a = self.pending(latched())
            rid = g.arm_ctx['id']
            out = g.update(make(), T0 + 0.5)
            self.assertEqual(codes(out), [('arm_rejected', 'ARM_REQUEST_GENERATION_CHANGED')], name)
            self.assertEqual((g.arm, g.arm_pending, g.arm_ctx, events(out)[0]['request_id']), (None, None, None, rid), name)
            for later, t in ((make(), T0 + 0.6), (state(), T0 + 0.7)):
                self.assertEqual((codes(g.update(later, t)), g.arm), ([], None), name)   # 늦은 상태로도 승인되지 않는다
            self.assertEqual(result_of(g.request(req(), T0 + 0.8))[0], 'REJECTED', name)

    def test_evidence_becoming_unknown_counts_as_change(self):
        g, _ = self.pending(latched())
        s = state(edge={'watchdog': None})
        self.assertEqual(codes(g.update(s, T0 + 0.5)), [('arm_rejected', 'ARM_REQUEST_GENERATION_CHANGED')])

    def test_same_generation_recovery_still_arms_and_reports_request(self):
        g, _ = self.pending(latched())
        rid = g.arm_ctx['id']
        out = g.update(state(), T0 + 1.0)
        self.assertEqual((codes(out), events(out)[0]['request_id'], g.arm_ctx), ([('armed', 'OK')], rid, None))

    def test_ready_session_pending_has_nothing_to_withdraw(self):
        g, a = self.pending(latched())                       # 결속기는 이미 STANDBY
        self.assertNotIn('edge_open', kinds(a))
        out = g.update(latched(), T0 + 5.0)
        self.assertNotIn('edge_withdraw', kinds(out))

    def test_expiry_and_generation_change_withdraw_the_opened_session(self):
        for later, t in ((held(), T0 + 5.0), (state(edge={'binder': 'OPENING', 'fault_epoch': 4}), T0 + 0.5)):
            g, a = self.pending(held())
            rid = g.arm_ctx['id']
            self.assertEqual([x for x in a if x[0] == 'edge_open'], [('edge_open', rid)])
            out = g.update(later, t)
            self.assertEqual([x for x in out if x[0] == 'edge_withdraw'], [('edge_withdraw', rid)])
            self.assertIsNone(g.arm)

    def test_exact_deadline_is_still_valid_and_just_after_withdraws(self):
        g, _ = self.pending(held())
        self.assertEqual(codes(g.update(state(), T0 + 3.0)), [('armed', 'OK')])
        g, _ = self.pending(held())
        out = g.update(state(), T0 + 3.001)
        self.assertEqual(codes(out), [('arm_rejected', 'ARM_REQUEST_EXPIRED')])
        self.assertIn('edge_withdraw', kinds(out))

    def test_consecutive_requests_supersede_and_take_over_the_session(self):
        g, a1 = self.pending(held())
        first = g.arm_ctx['id']
        g.update(held('OPENING'), T0 + 0.2)
        a2 = g.arm_request('admin', 'c1', T0 + 0.3)
        second = g.arm_ctx['id']
        self.assertNotEqual(first, second)
        self.assertEqual([(e['type'], e['request_id'], e['by']) for e in events(a2, 'arm_superseded')], [('arm_superseded', first, second)])
        self.assertEqual([x for x in a2 if x[0] == 'edge_open'], [('edge_open', second)])   # 열리던 세션을 넘겨받는다
        out = g.update(state(), T0 + 0.8)
        self.assertEqual((codes(out), events(out)[0]['request_id']), ([('armed', 'OK')], second))

    def test_second_request_has_its_own_window_and_generation(self):
        g, _ = self.pending(latched())
        g.update(CHANGED['edge_fault_epoch'](), T0 + 0.5)                 # 첫 요청 폐기
        s = state(edge={'fault_epoch': 4, 'safety': safety(fault_latched=True)})
        g.update(s, T0 + 0.6)
        g.arm_request('admin', 'c1', T0 + 0.6)
        self.assertEqual(codes(g.update(CHANGED['edge_fault_epoch'](), T0 + 1.0)), [('armed', 'OK')])

    def test_late_ready_session_after_expiry_never_arms(self):
        g, _ = self.pending(held())
        g.update(held('OPENING'), T0 + 4.0)
        for i, binder in enumerate(('ARMING', 'STANDBY', 'STANDBY')):
            out = g.update(state(edge={'binder': binder}), T0 + 4.1 + i * 0.1)
            self.assertEqual((codes(out), g.arm), ([], None))
        self.assertFalse(g.authority()['authorize'])

    def test_disarm_withdraws_only_a_pending_request(self):
        g, _ = self.pending(held())
        rid = g.arm_ctx['id']
        out = g.disarm('OPERATOR_DISARM', T0 + 0.5)
        self.assertEqual([x for x in out if x[0] == 'edge_withdraw'], [('edge_withdraw', rid)])
        self.assertEqual((g.arm_pending, g.arm_ctx, codes(g.update(state(), T0 + 0.6))), (None, None, []))
        g = GoalGate()
        g.update(state(), T0)
        g.arm_request('admin', 'c1', T0)
        self.assertNotIn('edge_withdraw', kinds(g.disarm('OPERATOR_DISARM', T0 + 0.5)))   # 승인 해제는 권한 철회로 처리한다

    def test_active_arm_is_not_disturbed(self):
        g = GoalGate()
        g.update(state(), T0)
        g.arm_request('admin', 'c1', T0)
        arm = g.arm
        again = g.arm_request('admin', 'c1', T0 + 1.0)
        self.assertEqual((codes(again), kinds(again)), ([('armed', 'ALREADY_ARMED')], ['event']))
        out = g.update(state(), T0 + 100.0)
        self.assertEqual((g.arm, kinds(out)), (arm, []))
        out = g.update(CHANGED['edge_fault_epoch'](), T0 + 101.0)           # 승인 뒤 세대 변화: 기존대로 해제, 회수 없음
        self.assertIsNone(g.arm)
        self.assertNotIn('edge_withdraw', kinds(out))

    def test_rejected_new_request_keeps_the_existing_pending(self):
        g, _ = self.pending(held())
        rid = g.arm_ctx['id']
        out = g.arm_request('admin', 'wrong-session', T0 + 0.2)
        self.assertEqual((codes(out), g.arm_ctx['id']), ([('arm_rejected', 'SESSION_MISMATCH')], rid))

    def test_withdrawn_hold_is_normal_waiting_in_status(self):
        g = GoalGate()
        g.update(state(edge={'binder': 'HOLD', 'binder_reason': 'OPEN_WITHDRAWN'}), T0)
        self.assertFalse([x for x in g.snapshot()['block_reasons'] if 'OPEN_WITHDRAWN' in x])


class BinderWithdrawTest(unittest.TestCase):
    def setUp(self):
        self.b = CommandBinder(Config(issuer_id=9), random.Random(1))
        self.e = FakeEdge(self.b)
        self.t = 10.0
        self.e.beat(self.t)

    def step(self, n=1, auth=None, vx=None):
        out = []
        for _ in range(n):
            self.t += 0.02
            self.e.beat(self.t)
            if vx is not None:
                self.b.on_twist(self.t, vx, 0.1)
            out += self.e.run(self.t, auth)
        return out

    def test_withdraw_before_open_is_sent(self):
        self.b.operator_open(self.t, 'r1')
        self.assertEqual(self.b.withdraw_open(self.t, 'r1'), 'WITHDRAWN')
        self.assertEqual((self.b.state, self.b.reason), (HOLD, 'OPEN_WITHDRAWN'))
        self.assertEqual([k for k, _ in self.step(10)], [])                  # open_session·send·revoke 아무것도 없다

    def test_late_open_result_after_withdraw_is_ignored(self):
        self.b.operator_open(self.t, 'r1')
        self.assertEqual([k for k, _ in self.b.tick(self.t + 0.02)], ['open_session'])
        self.b.withdraw_open(self.t + 0.03, 'r1')
        self.b.on_open_result(self.t + 0.05, True, 5, 99)                    # 늦은 수락
        self.assertEqual(self.b.state, HOLD)
        self.assertNotIn('send', [k for k, _ in self.step(20)])

    def test_withdraw_while_arming_before_envelope(self):
        self.b.operator_open(self.t, 'r1')
        self.b.tick(self.t + 0.01)
        self.b.on_open_result(self.t + 0.02, True, 1, 99)                    # 토큰이 새로 오기 전이라 아직 무장 명령 없음
        self.assertEqual(self.b.state, ARMING)
        self.assertEqual(self.b.withdraw_open(self.t + 0.03, 'r1'), 'WITHDRAWN')
        self.assertNotIn('send', [k for k, _ in self.step(10)])

    def test_armed_session_is_kept_zero_only(self):
        self.b.operator_open(self.t, 'r1')
        while self.b.state != ARMING or not self.b._arm_sent:
            self.step()
        # [V3 2026-11-30] 무장된 세션은 이제 Edge close_session으로 닫는다(확인 전까지 0 속도 유지). 이 대역 Edge는 닫기를 모른다.
        self.assertEqual(self.b.withdraw_open(self.t, 'r1'), 'CLOSING')
        self.step(20)
        self.assertEqual(self.b.state, STANDBY)
        self.e.sent.clear()
        out = self.step(20, vx=0.1)                                          # 속도가 있어도 승인 없이는 0
        self.assertTrue(self.e.sent and all(x['vx'] == 0.0 and x['wz'] == 0.0 for x in self.e.sent))
        self.assertNotIn('approve_drive', [k for k, _ in out])
        self.assertEqual(self.b.withdraw_open(self.t, 'r1'), 'NOT_OWNER')    # 회수 권한은 한 번

    def test_session_in_use_by_approval_is_untouched(self):
        self.b.operator_open(self.t, 'r1')
        self.step(20)
        self.step(10, auth='a1', vx=0.1)
        self.assertEqual(self.b.state, ACTIVE)
        self.assertEqual(self.b.withdraw_open(self.t, 'r1'), 'IN_USE')
        self.e.sent.clear()
        self.step(5, auth='a1', vx=0.1)
        self.assertEqual(self.b.state, ACTIVE)
        self.assertTrue(any(x['vx'] > 0 for x in self.e.sent))

    def test_only_the_owner_may_withdraw_and_takeover_moves_ownership(self):
        self.b.operator_open(self.t, 'r1')
        self.assertEqual(self.b.withdraw_open(self.t, 'other'), 'NOT_OWNER')
        self.assertEqual(self.b.withdraw_open(self.t, ''), 'NOT_OWNER')
        self.assertEqual(self.b.operator_open(self.t, 'r2'), 'ALREADY_OPEN')
        self.assertEqual(self.b.withdraw_open(self.t, 'r1'), 'NOT_OWNER')
        self.assertEqual(self.b.withdraw_open(self.t, 'r2'), 'WITHDRAWN')

    def test_reopen_after_withdraw_works(self):
        self.b.operator_open(self.t, 'r1')
        self.b.withdraw_open(self.t, 'r1')
        self.e.beat(self.t)
        self.assertEqual(self.b.operator_open(self.t, 'r2'), 'OK')
        self.step(20)
        self.assertEqual(self.b.state, STANDBY)


class WireForwardingTest(unittest.TestCase):
    """게이트 → central_local → (IPC) 경로가 요청 ID를 잃지 않는가. ROS 메시지 형식만 쓰고 노드·통신은 만들지 않는다."""

    def test_gate_node_publishes_request_ids(self):
        import json
        import types
        import goal_gate_node
        sent = []
        fake = types.SimpleNamespace(edge_op_pub=types.SimpleNamespace(publish=lambda m: sent.append(json.loads(m.data))))
        goal_gate_node.GateNode.run(fake, [('edge_open', 'r1'), ('edge_withdraw', 'r1')])
        self.assertEqual(sent, [{'op': 'open', 'request': 'r1'}, {'op': 'withdraw', 'request': 'r1'}])

    def test_central_local_forwards_request_ids(self):
        import json
        import types
        import central_local
        sent = []
        fake = types.SimpleNamespace(link=types.SimpleNamespace(send=lambda ch, data: sent.append(json.loads(data))))
        cls = next(v for v in vars(central_local).values() if isinstance(v, type) and hasattr(v, 'on_operator'))
        for d in ({'op': 'open', 'request': 'r1'}, {'op': 'withdraw', 'request': 'r1'}, {'op': 'close'}, {'op': 'other'}):
            cls.on_operator(fake, types.SimpleNamespace(data=json.dumps(d)))
        self.assertEqual(sent, [{'op': 'open', 'request': 'r1'}, {'op': 'withdraw', 'request': 'r1'}, {'op': 'close', 'request': ''}])


if __name__ == '__main__':
    unittest.main(verbosity=2)
