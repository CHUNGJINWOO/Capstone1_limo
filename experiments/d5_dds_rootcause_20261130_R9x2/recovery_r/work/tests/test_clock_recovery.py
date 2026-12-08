"""운영자 복구(R)의 판단 로직과 연결부 단위 시험. ROS 통신 없음(노드·토픽·서비스를 만들지 않는다).

세 층으로 나눈다.
  1) RecoveryController 단독: 만든 상태 값(view)으로 전제·순서·중단·횟수 제한을 본다(시간은 인자로 주므로 즉시 끝난다).
  2) 실제 감시기(ClockMonitorThread·ClockGate)와 합성 시계: 세대 교체가 옛 표본·옛 상태·옛 프로브 응답을 버리는지 본다(실시간, 수 초).
  3) 실제 결속기(CommandBinder)·센서 관문(StagingGuard): 복구용 세션 종료와 새 센서 세대.
한계: 두 호스트의 실제 시계, Edge Gate(C++)의 실제 응답, Fence·Nav2·탐색기의 동작은 여기서 검증하지 않는다(격리 ROS 시험의 몫).
"""
import json
import os
import secrets
import sys
import tempfile
import time
import unittest
from pathlib import Path

CAND = Path(__file__).resolve().parents[1] / 'candidate'
for p in ('clock_sync', 'gate', 'edge_link'):
    sys.path.insert(0, str(CAND / p))

import clock_link                                               # noqa: E402
import clock_recovery as cr                                     # noqa: E402
import sync_monitor                                             # noqa: E402
from d2_staging_guard import Config as GuardConfig, StagingGuard    # noqa: E402
from d5_command_binder import CommandBinder, HOLD, STANDBY          # noqa: E402

REASON = 'CLOCK_OFFSET_EXCEEDS_LIMIT'
EDGE_CLOCK = ('boot-e', 'a' * 16, 'C0A80001')


def good_attest(**over):
    a = {'gate_state': 'IDLE', 'armed': False, 'arm_pending': False, 'drive_authority': False, 'mapping': 'PAUSED',
         'nav_active': 0, 'nav_own_open': 0, 'foreign': 0, 'frontier_pending': 0, 'stationary_s': 5.0, 'odom_age_s': 0.05,
         'explore': {'present': True, 'restarted': True, 'pid': 4242, 'restarts': 1}}
    a.update(over)
    return a


def binder_view(**over):
    b = {'binder_state': 'HOLD', 'cleanup': None, 'last_close': None, 'active_authorization_id': None, 'edge_state': 'BOOT_STOPPED',
         'edge_boot_id': '7', 'edge_fault_epoch': 3, 'edge_approved': False, 'edge_heartbeat_age_s': 0.02}
    b.update(over)
    return b


class Sim:
    """RecoveryController를 만든 상태 값으로 몰아 본다. 감시기 상태는 0.5 s마다 새 프로브로 정상 평가가 나온다고 가정한다."""

    def __init__(self, **cfg):
        base = dict(enabled=True)
        base.update(cfg)
        self.c = cr.RecoveryController(cr.RecoveryConfig(**base))
        self.now, self.status_seq, self.probe_seq, self.session = 100.0, 0, 0, 's' * 16
        self.view = {'latched': None, 'gate_ok': True, 'gate_reason': 'OK', 'path_fault': None, 'monitor_latched': None,
                     'sensor_block': None, 'ipc_connected': True, 'monitor_status': None, 'latch_status': None,
                     'edge_clock': EDGE_CLOCK, 'binder': binder_view(), 'nonzero_twist_t': None, 'guard_ready': True}
        self.log = []

    def status(self, ok=True, new_probe=True):
        self.status_seq += 1
        if new_probe:
            self.probe_seq += 1
        self.view['monitor_status'] = {'seq': self.status_seq, 'central_session_id': self.session, 'ok': ok,
                                       'reason': 'OK' if ok else REASON, 'probe_seq': self.probe_seq, 'latched_fault': None}

    def step(self, dt=0.5, ok=True):
        self.now += dt
        self.status(ok)
        acts = self.c.observe(self.now, self.view) + self.c.tick(self.now, self.view)
        self.log += acts
        return acts

    def latch(self, reason=REASON, lo=-50_000_000, hi=0):
        self.view.update(latched=reason, gate_ok=False, gate_reason=reason, latch_status={'bound_lo_ns': lo, 'bound_hi_ns': hi})
        self.step(ok=False)

    def stabilize(self, seconds=11.0):
        for _ in range(int(seconds / 0.5)):
            self.step()

    def request(self, rid=None, reason=REASON, attest=None):
        rid = rid or secrets.token_hex(6)
        acts = self.c.request(self.now, {'request': rid, 'reason': reason, 'attest': good_attest() if attest is None else attest},
                              self.view)
        self.log += acts
        return rid, acts

    def kinds(self, acts):
        return [a[0] for a in acts]

    def code(self, acts):
        return [a[1].get('code') for a in acts if a[0] == 'event' and a[1]['type'] == 'clock_recover_rejected'][0]

    def complete(self, rid):
        """수락된 요청을 끝까지: Edge 닫힘 확인 → 세대 교체 → 새 세대 정상."""
        self.c.on_close_started('ALREADY_CLOSED')
        acts = self.step(0.01)
        self.assertin = None
        reset = [a for a in acts if a[0] == 'reset']
        assert reset, acts
        self.session = reset[0][1]
        self.view.update(latched=None, gate_ok=False, gate_reason='SYNC_MONITOR_MISSING', latch_status=None)
        self.step(0.5)
        self.view.update(gate_ok=True, gate_reason='OK')
        return self.step(0.5)


class PreconditionTest(unittest.TestCase):
    """T1: 전제를 하나씩 어기면 모두 거부되고 래치는 그대로다(동작에 close·reset이 없다)."""

    def ready(self, **cfg):
        s = Sim(**cfg)
        s.stabilize(2)
        s.latch()
        s.stabilize()
        return s

    def assert_rejected(self, s, acts, code):
        self.assertEqual(s.kinds(acts), ['event'], acts)
        self.assertTrue(s.code(acts).startswith(code), s.code(acts))
        self.assertEqual(s.c.state, cr.IDLE)
        self.assertEqual(s.c.counters['started'], 0)

    def test_accept_when_all_hold(self):
        s = self.ready()
        rid, acts = s.request()
        self.assertEqual(s.kinds(acts), ['event', 'close'])
        self.assertEqual(acts[1], ('close', rid))
        self.assertEqual(s.c.state, cr.CLOSING)
        self.assertTrue(s.c.recovering)

    def test_disabled_by_default(self):
        s = self.ready(enabled=False)
        self.assert_rejected(s, s.request()[1], 'RECOVER_DISABLED')

    def test_not_latched(self):
        s = Sim()
        s.stabilize()
        self.assert_rejected(s, s.request()[1], 'RECOVER_NOT_LATCHED')

    def test_reason_must_match_what_operator_saw(self):
        s = self.ready()
        self.assert_rejected(s, s.request(reason='CLOCK_PROBE_EXPIRED')[1], 'RECOVER_REASON_MISMATCH')

    def test_ineligible_reasons(self):
        for reason in ('EDGE_WALL_STEP_JUMP', 'EDGE_SUSPEND_RESUME', 'EDGE_BOOT_CHANGED', 'CENTRAL_NTP_SOURCE_CHANGED',
                       'EDGE_SESSION_CHANGED', 'SYNC_MONITOR_RESTARTED', 'CLOCK_PROBE_INTERVALS_CONTRADICT', 'PROBE_AUTH_FAILED',
                       'CLOCK_RECOVER_EDGE_IDENTITY_CHANGED', 'SOMETHING_NEW'):
            s = Sim()
            s.stabilize(2)
            s.latch(reason)
            s.stabilize()
            self.assert_rejected(s, s.request(reason=reason)[1], 'RECOVER_REASON_NOT_ELIGIBLE')

    def test_offset_proven_out_of_limit_is_not_recoverable(self):
        for lo, hi, code in ((29_000_000, 31_000_000, 'RECOVER_OFFSET_PROVEN_OUT_OF_LIMIT'),
                             (-90_000_000, -21_000_000, 'RECOVER_OFFSET_PROVEN_OUT_OF_LIMIT'),
                             (None, None, 'RECOVER_LATCH_BOUNDS_UNKNOWN')):
            s = Sim()
            s.stabilize(2)
            s.latch(lo=lo, hi=hi)
            s.stabilize()
            self.assert_rejected(s, s.request()[1], code)

    def test_not_stable_until_20_probes_and_10_s(self):
        s = Sim()
        s.stabilize(2)
        s.latch()
        for _ in range(19):
            s.step()
        self.assert_rejected(s, s.request()[1], 'RECOVER_NOT_STABLE')
        s.step()
        s.step()                          # 20개째 + 10 s 경과
        self.assertEqual(s.kinds(s.request()[1]), ['event', 'close'])

    def test_one_bad_evaluation_restarts_the_count(self):
        s = self.ready()
        s.step(ok=False)                  # 초과 표본 하나
        for _ in range(10):
            s.step()
        self.assert_rejected(s, s.request()[1], 'RECOVER_NOT_STABLE')

    def test_same_probe_is_not_counted_twice(self):
        s = Sim()
        s.stabilize(2)
        s.latch()
        s.step()
        for _ in range(60):               # 같은 프로브로 60번 평가(0.1 s 주기 평가를 흉내)
            s.now += 0.5
            s.status(new_probe=False)
            s.c.observe(s.now, s.view)
        self.assertEqual(s.c.stability.count, 1)

    def test_binder_and_edge_conditions(self):
        cases = ((dict(active_authorization_id='x'), 'RECOVER_AUTHORIZATION_ACTIVE'),
                 (dict(binder_state='ACTIVE'), 'RECOVER_BINDER_BUSY'), (dict(binder_state='CLOSING', cleanup={'phase': 'CLOSING'}), 'RECOVER_BINDER_BUSY'),
                 (dict(edge_heartbeat_age_s=0.6), 'RECOVER_EDGE_LINK_DOWN'), (dict(edge_heartbeat_age_s=None), 'RECOVER_EDGE_LINK_DOWN'),
                 (dict(edge_state='UNKNOWN'), 'RECOVER_EDGE_STATE'), (dict(edge_state='FAULT_LATCHED'), 'RECOVER_EDGE_STATE'),
                 (dict(edge_state='TIMEOUT_STOPPED'), 'RECOVER_EDGE_STATE'), (dict(edge_approved=True), 'RECOVER_EDGE_APPROVAL_ACTIVE'),
                 (dict(edge_boot_id='8'), 'RECOVER_EDGE_BOOT_CHANGED'))
        for over, code in cases:
            s = self.ready()
            s.view['binder'] = binder_view(**over)
            self.assert_rejected(s, s.request()[1], code)

    def test_armed_session_state_driving_is_accepted_when_not_approved(self):
        """[e1b] 래치 뒤의 보통 상태: 결속기 STANDBY, Edge 'DRIVING'(무장된 세션), 승인 없음 → 요청을 받는다. 승인이 있으면 거부."""
        s = self.ready()
        s.view['binder'] = binder_view(binder_state='STANDBY', edge_state='DRIVING', edge_approved=False)
        self.assertEqual(s.kinds(s.request()[1]), ['event', 'close'])
        s = self.ready()
        s.view['binder'] = binder_view(binder_state='STANDBY', edge_state='DRIVING', edge_approved=True)
        self.assert_rejected(s, s.request()[1], 'RECOVER_EDGE_APPROVAL_ACTIVE')

    def test_other_net_conditions(self):
        for key, value, code in (('path_fault', 'CLOCK_PATH_FAULT:EOF', 'RECOVER_PATH_FAULT'),
                                 ('monitor_latched', 'EDGE_WALL_STEP_JUMP', 'RECOVER_MONITOR_LATCHED'),
                                 ('sensor_block', 'SENSOR_PUBLISHER_CHANGED:/scan', 'RECOVER_SENSOR_BLOCK'),
                                 ('ipc_connected', False, 'RECOVER_IPC_DOWN'), ('edge_clock', None, 'RECOVER_EDGE_CLOCK_UNKNOWN')):
            s = self.ready()
            s.view[key] = value
            self.assert_rejected(s, s.request()[1], code)

    def test_recent_nonzero_twist(self):
        s = self.ready()
        s.view['nonzero_twist_t'] = s.now - 1.0
        self.assert_rejected(s, s.request()[1], 'RECOVER_TWIST_NOT_QUIET')
        s.view['nonzero_twist_t'] = s.now - 2.5
        self.assertEqual(s.kinds(s.request()[1]), ['event', 'close'])

    def test_gate_attest_each_item(self):
        cases = (dict(gate_state='CANCELING'), dict(gate_state='CANCEL_UNCONFIRMED'), dict(gate_state='ACTIVE'), dict(armed=True),
                 dict(arm_pending=True), dict(drive_authority=True), dict(mapping='RUNNING'), dict(mapping='PAUSE_REQUESTED'),
                 dict(nav_active=1), dict(nav_own_open=1), dict(foreign=1), dict(frontier_pending=1), dict(stationary_s=1.0),
                 dict(odom_age_s=1.5), dict(explore=None), dict(explore={'present': True, 'restarted': False, 'pid': 1, 'restarts': 0}),
                 dict(explore={'present': True}), dict(nav_active='0'), dict(armed=None))
        for over in cases:
            s = self.ready()
            self.assert_rejected(s, s.request(attest=good_attest(**over))[1], 'GATE_ATTEST_')
        s = self.ready()
        a = good_attest()
        del a['nav_own_open']             # 항목이 빠져도 거부(없다고 통과시키지 않는다)
        self.assert_rejected(s, s.request(attest=a)[1], 'GATE_ATTEST_NAV_OWN_OPEN')
        s = self.ready()
        self.assert_rejected(s, s.request(attest='yes')[1], 'GATE_ATTEST_MISSING')
        s = self.ready()                  # 탐색기가 없는 구성은 present=False로 통과
        self.assertEqual(s.kinds(s.request(attest=good_attest(explore={'present': False}))[1]), ['event', 'close'])

    def test_request_id_rules(self):
        s = self.ready()
        self.assert_rejected(s, s.request(rid='short')[1], 'RECOVER_BAD_REQUEST_ID')
        rid, acts = s.request()
        self.assertEqual(s.kinds(acts), ['event', 'close'])
        self.assertTrue(s.code(s.request()[1]).startswith('RECOVER_IN_PROGRESS'))


class SequenceTest(unittest.TestCase):
    def ready(self, **cfg):
        s = Sim(**cfg)
        s.stabilize(2)
        s.latch()
        s.stabilize()
        return s

    def test_full_success_order_and_counters(self):
        s = self.ready()
        rid, _ = s.request()
        s.c.on_close_started('CLOSING')
        s.view['binder'] = binder_view(binder_state='CLOSING', cleanup={'phase': 'CLOSING'}, edge_state='ARMED')
        self.assertEqual(s.step(0.1), [])                         # 아직 닫힘 확인 전: 세대를 바꾸지 않는다
        s.view['binder'] = binder_view(edge_fault_epoch=4, last_close={'request': rid, 'result': 'CONFIRMED'})
        acts = s.step(0.1)
        self.assertEqual(s.kinds(acts), ['event', 'reset'])
        new = acts[1][1]
        self.assertRegex(new, r'^[0-9a-f]{16}$')
        self.assertEqual(s.c.state, cr.WAIT_OK)
        self.assertTrue(s.c.recovering)                           # 새 세대가 정상이 될 때까지 '복구 중'
        s.session = new
        s.view.update(latched=None, gate_ok=False, gate_reason='SYNC_MONITOR_MISSING')
        self.assertEqual(s.step(0.5), [])
        s.view.update(gate_ok=True, gate_reason='OK')
        acts = s.step(0.5)
        self.assertEqual(s.kinds(acts), ['finish'])
        self.assertFalse(s.c.recovering)
        self.assertEqual(s.c.counters, {'requests': 1, 'rejected': 0, 'started': 1, 'succeeded': 1, 'failed': 0, 'latches': 1,
                                        'refault_after_recover': 0})
        self.assertEqual(s.c.snapshot(s.now)['recover_seq'], 1)
        self.assertEqual(s.c.snapshot(s.now)['session'], new)

    def test_close_not_confirmed_results_fail(self):
        for result in ('LATCHED', 'EDGE_REBOOTED', 'UNCONFIRMED'):
            s = self.ready()
            rid, _ = s.request()
            s.c.on_close_started('CLOSING')
            s.view['binder'] = binder_view(last_close={'request': rid, 'result': result})
            acts = s.step(0.1)
            self.assertEqual(acts[0][0], 'fail')
            self.assertTrue(acts[0][1].startswith('RECOVER_EDGE_CLOSE_' + result))
            self.assertEqual(acts[0][2], REASON)                  # 원래 사유로 래치 유지
            self.assertEqual(s.c.seq, 0)                          # 세대는 바꾸지 않았다

    def test_close_timeout(self):
        s = self.ready()
        s.request()
        s.c.on_close_started('CLOSING')
        s.view['binder'] = binder_view(binder_state='CLOSING', cleanup={'phase': 'CLOSING'}, edge_state='ARMED')
        acts = []
        for _ in range(12):
            acts = s.step(0.5)
            if acts:
                break
        self.assertTrue(acts[0][1].startswith('RECOVER_EDGE_CLOSE_TIMEOUT'), acts)

    def test_refault_during_each_phase_aborts(self):
        """T5·사용자 조건 ⑧: 복구 중 재장애면 즉시 중단하고 차단을 유지한다."""
        faults = (('path_fault', 'CLOCK_PATH_FAULT:EOF', 'RECOVER_ABORT_PATH_FAULT'),
                  ('monitor_latched', 'EDGE_WALL_STEP_JUMP', 'RECOVER_ABORT_MONITOR_LATCHED'),
                  ('sensor_block', 'MULTIPLE_SENSOR_PUBLISHERS:/scan', 'RECOVER_ABORT_SENSOR_BLOCK'),
                  ('ipc_connected', False, 'RECOVER_ABORT_IPC_DOWN'))
        for phase in ('closing', 'wait_ok'):
            for key, value, code in faults:
                s = self.ready()
                s.request()
                s.c.on_close_started('ALREADY_CLOSED')
                if phase == 'wait_ok':
                    s.session = [a for a in s.step(0.01) if a[0] == 'reset'][0][1]
                    s.view.update(latched=None, gate_ok=False)
                s.view[key] = value
                acts = s.step(0.1)
                self.assertEqual(acts[0][0], 'fail', (phase, key, acts))
                self.assertTrue(acts[0][1].startswith(code), acts[0][1])
                self.assertEqual(s.c.counters['failed'], 1)
                self.assertFalse(s.c.recovering)

    def test_edge_reboot_authorization_twist_during_recovery(self):
        for change, code in ((lambda s: s.view.update(binder=binder_view(edge_boot_id='9')), 'RECOVER_ABORT_EDGE_BOOT_CHANGED'),
                             (lambda s: s.view.update(binder=binder_view(active_authorization_id='a1')), 'RECOVER_ABORT_AUTHORIZATION_APPEARED'),
                             (lambda s: s.view.update(nonzero_twist_t=s.now + 0.05), 'RECOVER_ABORT_TWIST_APPEARED')):
            s = self.ready()
            s.request()
            s.c.on_close_started('ALREADY_CLOSED')
            change(s)
            acts = s.step(0.1)
            self.assertTrue(acts[0][1].startswith(code), acts)

    def test_bad_evaluation_while_closing_aborts(self):
        s = self.ready()
        s.request()
        s.c.on_close_started('CLOSING')
        s.view['binder'] = binder_view(binder_state='CLOSING', cleanup={'phase': 'CLOSING'}, edge_state='ARMED')
        acts = s.step(0.1, ok=False)
        self.assertTrue(acts[0][1].startswith('RECOVER_ABORT_NOT_STABLE'), acts)

    def test_relatch_in_new_generation_keeps_new_reason(self):
        s = self.ready()
        s.request()
        s.c.on_close_started('ALREADY_CLOSED')
        s.session = [a for a in s.step(0.01) if a[0] == 'reset'][0][1]
        s.view.update(latched='EDGE_WALL_STEP_JUMP', gate_ok=False)
        acts = s.step(0.5)
        self.assertEqual(acts[0][:1], ('fail',))
        self.assertEqual(acts[0][2], 'EDGE_WALL_STEP_JUMP')
        s.stabilize()                                              # 그 뒤의 요청은 새 사유(복구 불가)로 판단된다
        self.assertTrue(s.code(s.request(reason='EDGE_WALL_STEP_JUMP')[1]).startswith('RECOVER_REASON_NOT_ELIGIBLE'))

    def test_edge_clock_identity_change_across_generation(self):
        """세대 교체가 Edge 재부팅·보고기 교체·NTP 원천 변경을 가리면 안 된다 → 실패, 복구 불가 사유로 래치."""
        for other in (('boot-x', EDGE_CLOCK[1], EDGE_CLOCK[2]), (EDGE_CLOCK[0], 'b' * 16, EDGE_CLOCK[2]),
                      (EDGE_CLOCK[0], EDGE_CLOCK[1], 'C0A80002')):
            s = self.ready()
            s.request()
            s.c.on_close_started('ALREADY_CLOSED')
            s.session = [a for a in s.step(0.01) if a[0] == 'reset'][0][1]
            s.view.update(latched=None, gate_ok=True, edge_clock=other)
            acts = s.step(0.5)
            self.assertEqual(acts[0][0], 'fail')
            self.assertEqual(acts[0][2], 'CLOCK_RECOVER_EDGE_IDENTITY_CHANGED')
            self.assertNotIn('CLOCK_RECOVER_EDGE_IDENTITY_CHANGED', cr.ELIGIBLE_REASONS)

    def test_no_ok_without_new_edge_sample(self):
        s = self.ready()
        s.request()
        s.c.on_close_started('ALREADY_CLOSED')
        s.session = [a for a in s.step(0.01) if a[0] == 'reset'][0][1]
        s.view.update(latched=None, gate_ok=True, edge_clock=None)      # 새 세대의 Edge 표본이 아직 없다
        self.assertEqual(s.step(0.5), [])

    def test_t_rec_timeout(self):
        s = self.ready()
        s.request()
        s.c.on_close_started('ALREADY_CLOSED')
        s.session = [a for a in s.step(0.01) if a[0] == 'reset'][0][1]
        s.view.update(latched=None, gate_ok=False, gate_reason='CLOCK_PROBE_MISSING')
        acts = []
        for _ in range(25):
            acts = s.step(0.5, ok=False) if False else s.step(0.5)
            if acts:
                break
        self.assertTrue(acts[0][1].startswith('RECOVER_T_REC_TIMEOUT'), acts)
        self.assertEqual(acts[0][2], REASON)
        self.assertGreaterEqual(s.now - s.c.last_end, 0)

    def test_session_opened_during_wait_aborts(self):
        s = self.ready()
        s.request()
        s.c.on_close_started('ALREADY_CLOSED')
        s.session = [a for a in s.step(0.01) if a[0] == 'reset'][0][1]
        s.view.update(latched=None, gate_ok=False, binder=binder_view(binder_state='OPENING'))
        self.assertTrue(s.step(0.1)[0][1].startswith('RECOVER_ABORT_SESSION_OPENED'))

    def test_link_loss_or_edge_stop_state_aborts_in_wait_ok(self):
        """[검토 ④] 새 세대를 기다리는 동안 Edge 하트비트가 끊기거나 Edge가 정지·래치 상태가 되면 성공으로 끝나지 않는다."""
        for over, code in ((dict(edge_heartbeat_age_s=0.8), 'RECOVER_ABORT_EDGE_LINK_DOWN'),
                           (dict(edge_heartbeat_age_s=None), 'RECOVER_ABORT_EDGE_LINK_DOWN'),
                           (dict(edge_state='FAULT_LATCHED'), 'RECOVER_ABORT_EDGE_STATE'),
                           (dict(edge_state='TIMEOUT_STOPPED'), 'RECOVER_ABORT_EDGE_STATE'),
                           (dict(edge_state='NO_HEARTBEAT'), 'RECOVER_ABORT_EDGE_STATE'),
                           (dict(edge_approved=True), 'RECOVER_ABORT_EDGE_APPROVAL_APPEARED')):
            s = self.ready()
            s.request()
            s.c.on_close_started('ALREADY_CLOSED')
            s.session = [a for a in s.step(0.01) if a[0] == 'reset'][0][1]
            s.view.update(latched=None, gate_ok=True, binder=binder_view(**over))      # 시계는 정상으로 보이지만
            acts = s.step(0.5)
            self.assertEqual(acts[0][0], 'fail', (over, acts))
            self.assertTrue(acts[0][1].startswith(code), acts[0][1])
            self.assertEqual(s.c.counters['succeeded'], 0)

    def test_no_success_until_guard_ready(self):
        s = self.ready()
        s.request()
        s.c.on_close_started('ALREADY_CLOSED')
        s.session = [a for a in s.step(0.01) if a[0] == 'reset'][0][1]
        s.view.update(latched=None, gate_ok=True, guard_ready=False)
        self.assertEqual(s.step(0.5), [])
        s.view['guard_ready'] = True
        self.assertEqual(s.kinds(s.step(0.5)), ['finish'])

    def test_finish_failed_turns_success_into_failure(self):
        """[검토 ①] 센서 새 세대 시작이 실패하면 결과는 SUCCEEDED가 아니라 FAILED로 남는다."""
        s = self.ready()
        rid, _ = s.request()
        s.complete(rid)
        self.assertEqual(s.c.last_result['outcome'], 'SUCCEEDED')
        acts = s.c.finish_failed(s.now, 'RECOVER_GUARD_EPOCH_FAILED')
        self.assertEqual(acts[0][1]['type'], 'clock_recover_failed')
        self.assertEqual(s.c.last_result['outcome'], 'FAILED')
        self.assertEqual((s.c.counters['succeeded'], s.c.counters['failed']), (0, 1))
        self.assertIsNone(s.c.last_success)
        self.assertEqual(s.c.finish_failed(s.now, 'X'), [])            # 두 번 고치지 않는다

    def test_proven_out_of_limit_seen_during_latch_is_restart_only(self):
        """[검토 ②] 첫 래치 구간은 한도에 걸쳤어도, 래치 중 한 번이라도 '구간 전체가 한도 밖'이 보이면 재시작 전용."""
        s = Sim()
        s.stabilize(2)
        s.latch()                                                      # 걸친 구간(적격)
        s.stabilize(3)
        s.now += 0.5
        s.status(ok=False)
        s.view['monitor_status'].update(bound_lo_ns=24_000_000, bound_hi_ns=26_000_000)   # 실제 어긋남 관측
        s.log += s.c.observe(s.now, s.view)
        s.stabilize()                                                  # 그 뒤 10 s 넘게 안정
        self.assertEqual(s.code(s.request()[1]), 'RECOVER_OFFSET_PROVEN_OUT_OF_LIMIT')
        self.assertEqual(len([a for a in s.log if a[0] == 'event' and a[1]['type'] == 'clock_latch_proven_out_of_limit']), 1)

    def test_proven_out_seen_in_new_generation_after_failed_recovery(self):
        s = self.ready()
        s.request()
        s.c.on_close_started('ALREADY_CLOSED')
        s.session = [a for a in s.step(0.01) if a[0] == 'reset'][0][1]
        s.view.update(latched=None, gate_ok=False)
        s.now += 0.5
        s.status(ok=False)
        s.view['monitor_status'].update(bound_lo_ns=-40_000_000, bound_hi_ns=-30_000_000)  # 새 세대가 한도 밖
        s.log += s.c.observe(s.now, s.view) + s.c.tick(s.now, s.view)
        for _ in range(25):
            if any(a[0] == 'fail' for a in s.step(0.5, ok=False)):
                break
        s.view.update(latched=REASON, gate_ok=False, latch_status={'bound_lo_ns': -50_000_000, 'bound_hi_ns': 0})
        s.stabilize(61)
        self.assertEqual(s.code(s.request()[1]), 'RECOVER_OFFSET_PROVEN_OUT_OF_LIMIT')

    def test_abort_from_caller(self):
        s = self.ready()
        s.request()
        acts = s.c.abort(s.now, 'RECOVER_CLOSE_REFUSED:IN_USE')
        self.assertEqual(acts[0][:2], ('fail', 'RECOVER_CLOSE_REFUSED:IN_USE'))
        self.assertEqual(s.c.abort(s.now, 'X'), [])


class RateLimitTest(unittest.TestCase):
    """T7 + 재시도 상한 셋(실행 누적·시간 창·연속 실패)을 설정으로 분리했는지."""

    def cycle(self, s, expect_ok=True):
        """안정화 → 요청 → 성공 → 60 s 넘겨 재래치."""
        s.stabilize()
        rid, acts = s.request()
        if s.kinds(acts) != ['event', 'close']:
            return s.code(acts)
        s.complete(rid)
        return None

    def relatch_later(self, s, after=70.0):
        s.now += after
        s.latch()

    def test_gap_between_attempts(self):
        s = Sim()
        s.stabilize(2)
        s.latch()
        self.assertIsNone(self.cycle(s))
        s.now += 5
        s.latch()                                                   # 5 s 뒤 재래치 = 복구 뒤 재장애
        s.stabilize()                                               # 11 s 뒤: 아직 60 s 전
        self.assertEqual(s.code(s.request()[1]), 'RECOVER_RATE_LIMITED:GAP')
        s.stabilize(50)
        self.assertEqual(s.kinds(s.request()[1]), ['event', 'close'])
        self.assertEqual(s.c.counters['refault_after_recover'], 1)

    def test_run_limit_three_then_exhausted(self):
        s = Sim()
        s.stabilize(2)
        s.latch()
        for _ in range(3):
            self.assertIsNone(self.cycle(s))
            self.relatch_later(s)
        s.stabilize()
        self.assertEqual(self.cycle(s), 'RECOVER_RATE_LIMITED:RUN_LIMIT')
        self.assertEqual(s.c.exhausted, 'RUN_LIMIT')
        ex = [a[1] for a in s.log if a[0] == 'event' and a[1]['type'] == 'clock_recover_exhausted']
        self.assertEqual(len(ex), 1)                                # 소진은 한 번, 사유와 함께 기록
        self.assertEqual(ex[0]['code'], 'RUN_LIMIT')
        self.assertEqual(s.c.counters['succeeded'], 3)
        self.assertEqual(s.c.counters['latches'], 4)
        s.now += 3600
        s.stabilize()
        self.assertEqual(self.cycle(s), 'RECOVER_RATE_LIMITED:RUN_LIMIT')      # 시간이 지나도 풀리지 않는다(재시작만)

    def test_failed_attempts_count_toward_run_limit(self):
        s = Sim()
        s.stabilize(2)
        s.latch()
        for _ in range(3):
            s.stabilize(61)
            s.request()
            s.c.on_close_started('ALREADY_CLOSED')
            s.view['path_fault'] = 'X'
            s.step(0.1)
            s.view['path_fault'] = None
        s.stabilize(61)
        self.assertEqual(s.code(s.request()[1]), 'RECOVER_RATE_LIMITED:RUN_LIMIT')
        self.assertEqual(s.c.counters['failed'], 3)

    def test_window_limit_is_temporary(self):
        s = Sim(max_per_run=10, window_s=600.0, max_in_window=2)
        s.stabilize(2)
        s.latch()
        for _ in range(2):
            self.assertIsNone(self.cycle(s))
            self.relatch_later(s)
        s.stabilize()
        self.assertEqual(self.cycle(s), 'RECOVER_RATE_LIMITED:WINDOW_LIMIT')
        self.assertIsNone(s.c.exhausted)
        s.now += 600
        s.stabilize()
        self.assertIsNone(self.cycle(s))

    def test_consecutive_fail_limit(self):
        s = Sim(max_per_run=10, max_consecutive_fail=2)
        s.stabilize(2)
        s.latch()
        self.assertIsNone(self.cycle(s))
        s.now += 5
        s.latch()                                                   # 60 s 안의 재장애 = 연속 실패 1
        s.stabilize(61)
        s.request()
        s.c.on_close_started('ALREADY_CLOSED')
        s.view['ipc_connected'] = False
        s.step(0.1)                                                 # 복구 실패 = 연속 실패 2
        s.view['ipc_connected'] = True
        s.stabilize(61)
        self.assertEqual(s.code(s.request()[1]), 'RECOVER_RATE_LIMITED:CONSECUTIVE_FAIL_LIMIT')
        self.assertEqual(s.c.exhausted, 'CONSECUTIVE_FAIL_LIMIT')

    def test_success_without_refault_resets_consecutive(self):
        s = Sim(max_per_run=10, max_consecutive_fail=2)
        s.stabilize(2)
        s.latch()
        for _ in range(4):
            self.assertIsNone(self.cycle(s))
            self.relatch_later(s, 70.0)                             # 60 s 넘겨 재래치: 연속 실패로 세지 않는다
        self.assertEqual(s.c.consecutive_fail, 0)

    def test_replayed_request_id(self):
        s = Sim()
        s.stabilize(2)
        s.latch()
        s.stabilize()
        rid, _ = s.request()
        s.complete(rid)
        self.relatch_later(s)
        s.stabilize()
        self.assertEqual(s.code(s.request(rid=rid)[1]), 'RECOVER_REQUEST_REPLAYED')

    def test_weaker_than_approved(self):
        self.assertEqual(cr.weaker_than_approved(cr.RecoveryConfig(enabled=True)), [])
        for over in (dict(n_ok=19), dict(ok_span_s=9.9), dict(gap_s=59.0), dict(max_per_run=4), dict(max_per_run=0)):
            self.assertTrue(cr.weaker_than_approved(cr.RecoveryConfig(enabled=True, **over)), over)
        # 더 엄격한 값과 추가 상한은 약화가 아니다
        self.assertEqual(cr.weaker_than_approved(cr.RecoveryConfig(n_ok=60, ok_span_s=30, gap_s=120, max_per_run=2,
                                                                   window_s=600, max_in_window=4, max_consecutive_fail=2)), [])

    def test_limit_constant_matches_monitor(self):
        self.assertEqual(cr.CLOCK_LIMIT_NS, sync_monitor.CLOCK_LIMIT_NS)


# ---------------- 2) 실제 감시기 + 합성 시계 ----------------
class EdgeClock:
    """edge_clock_reporter 흉내(같은 프로세스). delay_s: 응답을 늦게 받는 것처럼 t4를 미룬다(왕복 시간 급등)."""

    def __init__(self, mon, key, control):
        self.m, self.key, self.src = mon, key, clock_link.ChronySource('synthetic:' + control, True)
        self.session, self.boot, self.seq, self.next_health, self.bias = secrets.token_hex(8), 'boot-e', 0, 0.0, 0
        self.delay_s, self.replies, self.silent = 0.0, [], False     # silent: 보고·응답을 멈춘다(링크 단절·보고기 정지 흉내)

    def step(self):
        probe = self.m.due_probe()
        if self.silent:
            return None
        now = time.monotonic()
        if now >= self.next_health:
            self.next_health = now + clock_link.HEALTH_PERIOD_S
            line, self.bias = self.src.sample()
            self.seq += 1
            self.m.on_edge_health(clock_link.health_message('edge', 'limo-01', self.boot, self.session, self.seq, line, self.bias, self.key),
                                  time.monotonic_ns())
        if probe:
            r = clock_link.probe_reply(probe, 'limo-01', self.boot, self.bias, self.key, time.monotonic_ns(), time.time_ns(),
                                       session_id=self.session)
            self.replies.append(r)
            if self.delay_s:
                time.sleep(self.delay_s)
            return self.m.on_probe_reply(r, time.monotonic_ns(), time.time_ns())


class MonitorGenerationTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        d = self.tmp.name
        self.cctl, self.ectl = d + '/central.json', d + '/edge.json'
        for p in (self.cctl, self.ectl):
            with open(p, 'w') as f:
                json.dump({}, f)
        self.key = secrets.token_bytes(32)
        self.mon = clock_link.ClockMonitorThread('limo-01', self.key, clock_link.ChronySource('synthetic:' + self.cctl, True))
        self.gate = clock_link.ClockGate()
        self.edge = EdgeClock(self.mon, self.key, self.ectl)
        self.stab = cr.StabilityTracker()
        self.mon.start()

    def tearDown(self):
        self.mon.close()
        self.tmp.cleanup()

    def spin(self, seconds, until=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.edge.step()
            st = self.mon.latest()
            if st:
                self.gate.feed(st, st['issued_mono_ns'])
                self.stab.feed(st, time.monotonic())
            self.gate.check(time.monotonic_ns())
            if until and until():
                return True
            time.sleep(0.01)
        return False

    def spike_latch(self):
        """왕복 시간 급등 한 번(응답 60 ms 지연) → 불확실도 30 ms → CLOCK_OFFSET_EXCEEDS_LIMIT 래치. 구간은 한도에 걸친다."""
        self.assertTrue(self.spin(4.0, lambda: self.gate.ok), self.gate.reason)
        self.edge.delay_s = 0.06
        self.assertTrue(self.spin(3.0, lambda: self.gate.latched is not None), self.gate.reason)
        self.edge.delay_s = 0.0
        return dict(self.gate.status)

    def test_spike_latches_with_bounds_straddling_limit_and_monitor_recovers_alone(self):
        st = self.spike_latch()
        self.assertEqual(self.gate.latched, 'CLOCK_OFFSET_EXCEEDS_LIMIT')
        self.assertIsNone(cr.reason_eligible(self.gate.latched, st), st)
        # 감시기 자체 판정은 다음 프로브부터 다시 정상이 되지만(래치 아님) 소비 측은 래치를 유지한다 = 안정 계수의 근거
        self.assertTrue(self.spin(4.0, lambda: self.stab.count >= 3))
        self.assertFalse(self.gate.ok)
        self.assertEqual(self.gate.latched, 'CLOCK_OFFSET_EXCEEDS_LIMIT')

    def test_constant_offset_latch_is_proven_out_of_limit(self):
        self.assertTrue(self.spin(4.0, lambda: self.gate.ok))
        with open(self.ectl, 'w') as f:
            json.dump({'wall_bias_ns': 30_000_000}, f)
        self.assertTrue(self.spin(3.0, lambda: self.gate.latched is not None))
        if self.gate.latched == 'CLOCK_OFFSET_EXCEEDS_LIMIT':       # step 검출이 먼저 걸리면 사유 자체가 복구 불가다
            self.assertEqual(cr.reason_eligible(self.gate.latched, self.gate.status), 'RECOVER_OFFSET_PROVEN_OUT_OF_LIMIT')
        else:
            self.assertEqual(cr.reason_eligible(self.gate.latched, self.gate.status), 'RECOVER_REASON_NOT_ELIGIBLE')

    def test_generation_change_discards_and_reaches_ok_again(self):
        self.spike_latch()
        self.spin(1.0)
        before = self.mon.edge_identity()
        old_session, old_reply = self.mon.session_id, self.edge.replies[-1]
        old_status = self.mon.latest()
        new = secrets.token_hex(8)
        self.assertIsNone(self.mon.recover(new))
        self.gate.reset_for(new)
        # 폐기 확인: 표본·프로브·대기 요청·상태가 비었다(재시작 직후와 같은 '비어 있음')
        m = self.mon.monitor
        self.assertIsNone(m.edge_sample)
        self.assertIsNone(m.last_probe)
        self.assertEqual(m.pending_probes, {})
        self.assertIsNone(m.edge_ref_id_initial)
        self.assertIsNone(self.mon.latest())
        self.assertIsNone(self.mon.edge_identity())
        self.assertEqual(self.mon.session_id, new)
        self.assertFalse(self.gate.ok)
        self.assertIsNone(self.gate.latched)
        self.assertEqual(self.gate.check(time.monotonic_ns()) or (False, self.gate.reason), (False, 'SYNC_MONITOR_MISSING'))
        # 옛 세대의 프로브 응답이 늦게 와도 받아들이지 않고, 래치도 하지 않는다
        self.assertFalse(self.mon.on_probe_reply(old_reply, time.monotonic_ns(), time.time_ns()))
        self.assertIn('PROBE_SESSION_MISMATCH', self.mon.rejects())
        self.assertIsNone(m.latched_fault)
        # 새 세대가 처음부터 다시 정상에 도달한다
        self.assertTrue(self.spin(4.0, lambda: self.gate.ok), self.gate.reason)
        self.assertEqual(self.gate.status['central_session_id'], new)
        self.assertNotEqual(new, old_session)
        self.assertEqual(self.mon.edge_identity(), before)           # 같은 Edge 부팅·보고기·원천
        off, unc = self.gate.offsets()
        self.assertLessEqual(abs(off) + unc, 20_000_000)             # 한도는 그대로
        # 옛 세대의 상태가 다시 들어오면 기존 규칙대로 래치(옛 상태가 새 세대를 대신하지 못한다)
        self.gate.feed({**old_status, 'seq': 10 ** 9}, time.monotonic_ns())
        self.assertEqual(self.gate.latched, 'SYNC_MONITOR_RESTARTED')

    def test_old_generation_status_cannot_open_reset_gate(self):
        self.spike_latch()
        self.spin(1.0, lambda: (self.mon.latest() or {}).get('ok'))
        old_ok = self.mon.latest()
        self.assertTrue(old_ok['ok'])
        g = clock_link.ClockGate()
        g.reset_for(secrets.token_hex(8))
        g.feed({**old_ok, 'seq': 5}, time.monotonic_ns())            # 옛 세션 ID의 '정상' 상태
        self.assertEqual(g.check(time.monotonic_ns()), (False, 'SYNC_MONITOR_RESTARTED'))

    def test_new_generation_spike_latches_again(self):
        """T6: 복구 직후의 초과 표본은 즉시 다시 래치된다(복구가 판정을 느슨하게 하지 않는다)."""
        self.spike_latch()
        new = secrets.token_hex(8)
        self.assertIsNone(self.mon.recover(new))
        self.gate.reset_for(new)
        self.assertTrue(self.spin(4.0, lambda: self.gate.ok))
        self.edge.delay_s = 0.06
        self.assertTrue(self.spin(3.0, lambda: self.gate.latched is not None))
        self.assertEqual(self.gate.latched, 'CLOCK_OFFSET_EXCEEDS_LIMIT')

    def test_recover_refused_on_path_fault_monitor_latch_and_bad_ids(self):
        self.assertTrue(self.spin(4.0, lambda: self.gate.ok))
        self.assertEqual(self.mon.recover('not-hex'), 'BAD_SESSION_ID')
        self.assertEqual(self.mon.recover(self.mon.session_id), 'SESSION_ID_REUSED')
        self.edge.boot = 'boot-other'                                # Edge 재부팅 → 감시기 자체 래치
        self.assertTrue(self.spin(3.0, lambda: self.mon.monitor.latched_fault is not None))
        self.assertTrue(self.mon.recover(secrets.token_hex(8)).startswith('MONITOR_LATCHED:'))
        self.mon.fail_path('CLOCK_PATH_FAULT:EOF', True)
        self.assertTrue(self.mon.recover(secrets.token_hex(8)).startswith('PATH_FAULT:'))

    def test_central_continuity_survives_generation_change(self):
        """세대 교체는 Central 자신의 표본·기준 ID를 버리지 않는다(노트북 시계 감시가 끊기지 않게)."""
        self.assertTrue(self.spin(4.0, lambda: self.gate.ok))
        c_before, ref_before = self.mon.monitor.central_sample, self.mon.monitor.central_ref_id_initial
        self.assertIsNone(self.mon.recover(secrets.token_hex(8)))
        self.assertIsNotNone(self.mon.monitor.central_sample)
        self.assertEqual(self.mon.monitor.central_sample.boot_id, c_before.boot_id)
        self.assertEqual(self.mon.monitor.central_ref_id_initial, ref_before)
        # 세대 교체 뒤에도 Central 자기 표본이 같은 실행 식별자로 이어져 CENTRAL_SESSION_CHANGED로 래치되지 않는다(처음 구현의 결함)
        self.spin(1.5)
        self.assertIsNone(self.mon.monitor.latched_fault)
        self.assertEqual(self.mon.monitor.central_sample.session_id, c_before.session_id)


# ---------------- 3) 결속기·센서 관문 ----------------
class BinderCloseTest(unittest.TestCase):
    def armed_standby(self):
        b, t = CommandBinder(), [10.0]
        tok = [100]

        def hb(state, session=0, gen=0, fault_epoch=3, approved=False):
            tok[0] += 1
            b.on_heartbeat(t[0], tok[0], gen, session, state, '', 7, fault_epoch, approved, 0)
        hb(0)
        self.assertEqual(b.operator_open(t[0], 'arm-1'), 'OK')
        b.tick(t[0])
        b.on_open_result(t[0], True, 1, 555)
        edge_state = 1                                              # SESSION_PENDING → 무장 명령을 받으면 ARMED(2)
        for _ in range(10):
            t[0] += 0.05
            hb(edge_state, b.session_id, 1)
            for kind, arg in b.tick(t[0]):
                if kind == 'send':
                    edge_state = 2
        self.assertEqual(b.state, STANDBY, b.reason)
        return b, t, hb

    def test_close_for_recovery_closes_gracefully_and_confirms_by_heartbeat(self):
        b, t, hb = self.armed_standby()
        self.assertEqual(b.close_for_recovery(t[0], 'rec-12345678'), 'CLOSING')
        self.assertEqual(b.snapshot(t[0])['binder_state'], 'CLOSING')
        self.assertEqual(b.operator_open(t[0], 'arm-2'), 'CLEANUP_PENDING')      # 닫는 동안 새 세션 금지
        kinds = []
        for _ in range(3):                                                       # 닫힘 확인 전의 몇 주기
            kinds += [k for k, _ in b.tick(t[0])]
            t[0] += 0.05
            hb(2, b.session_id, 1)
        self.assertIn('close_session', kinds)
        self.assertIn('send', kinds)                                             # 확인 전까지 0 속도 송신 유지(Edge 래치 방지)
        t[0] += 0.1
        hb(0, 0, 0, fault_epoch=4)                                               # Edge: 세션 닫힘, fault_epoch+1
        b.tick(t[0])
        snap = b.snapshot(t[0])
        self.assertEqual(snap['binder_state'], HOLD)
        self.assertEqual(snap['binder_reason'], 'SESSION_CLOSED')
        self.assertEqual(snap['last_close']['request'], 'rec-12345678')
        self.assertEqual(snap['last_close']['result'], 'CONFIRMED')
        self.assertIsNone(snap['cleanup'])

    def test_already_closed_and_in_use(self):
        b = CommandBinder()
        self.assertEqual(b.close_for_recovery(1.0, 'rec-12345678'), 'ALREADY_CLOSED')
        b, t, hb = self.armed_standby()
        b.close_for_recovery(t[0], 'rec-aaaaaaaa')
        self.assertEqual(b.close_for_recovery(t[0], 'rec-bbbbbbbb'), 'CLEANUP_PENDING')

    def test_old_authorization_after_close_gives_zero_velocity(self):
        """사용자 조건 ③④: 닫힌 뒤 늦게 도착한 옛 authorization·옛 open 응답은 명령을 만들지 못한다."""
        b, t, hb = self.armed_standby()
        b.close_for_recovery(t[0], 'rec-12345678')
        b.tick(t[0])
        t[0] += 0.1
        hb(0, 0, 0, fault_epoch=4)
        b.tick(t[0])
        b.on_authority(t[0], True, 'old-auth', 7, 3)                             # 옛 승인(옛 fault_epoch)
        b.on_twist(t[0], 0.1, 0.0)
        b.on_open_result(t[0], True, 9, 999)                                     # 늦게 온 open 응답
        b.on_approve_result(t[0], True, '', 'old-auth')                          # 늦게 온 승인 응답
        for _ in range(20):
            t[0] += 0.05
            hb(0, 0, 0, fault_epoch=4)
            for kind, arg in b.tick(t[0]):
                self.assertNotEqual(kind, 'approve_drive')
                if kind == 'send':
                    self.assertEqual((arg['vx'], arg['wz']), (0.0, 0.0))
        self.assertEqual(b.state, HOLD)

    def test_withdraw_open_unchanged(self):
        b, t, hb = self.armed_standby()
        self.assertEqual(b.withdraw_open(t[0], 'other'), 'NOT_OWNER')
        self.assertEqual(b.withdraw_open(t[0], 'arm-1'), 'CLOSING')


class CloseCallSiteTest(unittest.TestCase):
    """Claude-03 수용 조건: close_for_recovery는 복구 절차 안에서만 불린다. 기존 operator_close의 뜻은 그대로다."""

    def test_single_call_site_inside_recovery_run(self):
        callers = {}
        for f in sorted(CAND.rglob('*.py')):
            n = f.read_text().count('.close_for_recovery(')
            if n:
                callers[f.name] = n
        self.assertEqual(callers, {'central_net.py': 1})
        src = (CAND / 'edge_link/central_net.py').read_text()
        body = src[src.index('    def recovery_run('):src.index('    def on_recover_request(')]
        self.assertIn('.close_for_recovery(', body)                 # 그 한 곳은 복구 동작 실행 함수 안이다
        self.assertIn("elif kind == 'close':", body)

    def test_close_action_only_after_all_preconditions(self):
        s = Sim()
        s.stabilize(2)
        s.latch()
        for _ in range(5):                                          # 안정 전: 거부, close 동작 없음
            s.step()
            self.assertNotIn('close', s.kinds(s.request()[1]))
        s.stabilize()
        self.assertIn('close', s.kinds(s.request()[1]))

    def test_operator_close_unchanged(self):
        base = Path(__file__).resolve().parents[2] / 'base/candidate/edge_link/d5_command_binder.py'
        if not base.exists():
            self.skipTest('기준 사본 없음')
        def body(text):
            i = text.index('    def operator_close(')
            return text[i:text.index('    def on_authority(', i)]
        self.assertEqual(body(base.read_text()), body((CAND / 'edge_link/d5_command_binder.py').read_text()))


class GuardEpochTest(unittest.TestCase):
    def test_recover_epoch(self):
        g = StagingGuard(GuardConfig())
        self.assertFalse(g.recover_epoch(1.0, 1_000))                             # Edge 부팅 ID를 모르면 하지 않는다
        g.clock_offset_ns, g.clock_uncertainty_ns = 0, 1_000_000
        g.on_heartbeat(10.0, 10_000_000_000, 7, 0)
        self.assertIsNone(g.accept('scan', 12.0, 12_000_000_000))
        g.check_camera_info(('f', 1))
        g.block = 'CLOCK_CLOCK_OFFSET_EXCEEDS_LIMIT'
        epoch = g.epoch
        g.on_heartbeat(19.9, 19_900_000_000, 7, 0)                                # 하트비트는 래치 중에도 계속 온다(링크 단절 세대와 구분)
        g.block = 'CLOCK_CLOCK_OFFSET_EXCEEDS_LIMIT'
        epoch = g.epoch
        self.assertTrue(g.recover_epoch(20.0, 20_000_000_000))
        self.assertEqual(g.epoch, epoch + 1)
        self.assertEqual(g.since_ns, 20_000_000_000)
        self.assertIsNone(g.block)
        self.assertIsNone(g.caminfo_fp)
        self.assertEqual(g.last_stamp, {})
        self.assertFalse(g.connected)                                             # 다음 하트비트가 다시 확인한다
        self.assertEqual(g.count['epoch_start_CLOCK_RECOVER'], 1)
        g.on_heartbeat(20.1, 20_100_000_000, 7, 0)
        self.assertTrue(g.connected)
        self.assertEqual(g.accept('scan', 20.5, 20_500_000_000), 'RECONNECT_BACKLOG_HOLD')   # 새 세대 직후 1 s는 버린다
        self.assertEqual(g.accept('scan', 21.5, 19_999_999_999), 'PRE_EPOCH')                # 래치 동안의 옛 표본
        self.assertIsNone(g.accept('scan', 21.5, 21_400_000_000))
        self.assertEqual(g.session_json()['epoch'], epoch + 1)
        self.assertEqual(g.status()['motion_authority'], 'NONE')


if __name__ == '__main__':
    unittest.main()
