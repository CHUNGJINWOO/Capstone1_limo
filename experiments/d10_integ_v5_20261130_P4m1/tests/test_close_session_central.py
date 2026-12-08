"""[V3 2026-11-30] Central 쪽 close_session 연결 시험: 결속기(d5_command_binder) + 게이트 판정. ROS 없음.
Edge 대역(CloseEdge)은 K2c8 C++ 코어의 규칙을 그대로 흉내 낸다(실제 코어는 K2c8 gtest 66/66이 본다):
  같은 boot·session·generation일 때만 닫기, 닫으면 BOOT_STOPPED·fault_epoch+1·session_id 유지, 중복은 ALREADY_CLOSED,
  TIMEOUT_STOPPED·FAULT_LATCHED는 닫지 않음, 무장 뒤 명령이 2 s 끊기면 TIMEOUT → 2 s 뒤 FAULT_LATCHED.
실행: python3 -s -B tests/test_close_session_central.py"""
import random
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'candidate/edge_link'))
sys.path.insert(0, str(ROOT / 'tests'))
from d5_command_binder import HOLD, STANDBY, CommandBinder, Config   # noqa: E402
from test_d5_unit import GoalGate, state                              # noqa: E402

BOOT = 7


class CloseEdge:
    def __init__(self, b, answer=True, close_works=True):
        self.b, self.answer, self.close_works = b, answer, close_works
        self.hb = dict(token=0, generation=0, session_id=0, state=0, reason='BOOT', boot_id=BOOT, fault_epoch=3, approved=False,
                       approval_epoch=0)
        self.last_cmd = None
        self.stopped_at = None
        self.closed = None
        self.requests, self.sent, self.replies = [], [], []

    def beat(self, now, **over):
        self.hb.update(over)
        st = self.hb['state']
        if st == 2 and self.last_cmd is not None and now - self.last_cmd >= 2.0:      # ARMED 유휴 → TIMEOUT
            self.hb.update(state=4, reason='ARMED_IDLE_TIMEOUT', fault_epoch=self.hb['fault_epoch'] + 1)
            self.stopped_at = self.last_cmd + 2.0
        if self.hb['state'] == 4 and now - self.stopped_at >= 2.0:                    # TIMEOUT → LATCH
            self.hb.update(state=5, reason='LINK_LOST', fault_epoch=self.hb['fault_epoch'] + 1)
        self.hb['token'] += 1
        self.b.on_heartbeat(now, **{k: v for k, v in self.hb.items()})

    def close(self, a):
        h = self.hb
        if a['boot_id'] != h['boot_id']:
            return False, 'BOOT_MISMATCH'
        if h['state'] == 5:
            return False, 'LATCHED'
        if self.closed == (a['session_id'], a['generation']):
            return True, 'ALREADY_CLOSED'
        if (a['session_id'], a['generation']) != (h['session_id'], h['generation']):
            return False, 'STALE_SESSION'
        if h['state'] in (0, 4):
            return False, 'STOPPED_NOT_CLOSABLE'
        h.update(state=0, reason='SESSION_CLOSED', fault_epoch=h['fault_epoch'] + 1, approved=False)
        self.closed = (a['session_id'], a['generation'])
        return True, 'SESSION_CLOSED'

    def run(self, now, auth=None):
        if auth is not None:
            self.b.on_authority(now, True, auth, BOOT, self.hb['fault_epoch'])
        out = self.b.tick(now)
        for kind, arg in out:
            if kind == 'open_session':
                self.hb.update(session_id=arg, generation=self.hb['generation'] + 1, state=1)
                self.b.on_open_result(now, True, self.hb['generation'], 99)
            elif kind == 'send':
                self.sent.append(arg)
                if self.hb['state'] in (1, 2) and (arg['session_id'], arg['generation']) == (self.hb['session_id'], self.hb['generation']):
                    self.last_cmd = now
                    if arg['nonce'] == 99:
                        self.hb['state'] = 2
            elif kind == 'approve_drive':
                self.hb.update(approved=True, approval_epoch=arg['approval_epoch'])
                self.b.on_approve_result(now, True, 'APPROVED', arg['authorization_id'])
            elif kind == 'close_session':
                self.requests.append(dict(arg))
                if self.close_works:
                    ok, why = self.close(arg)
                    self.replies.append((ok, why))
                    if self.answer:
                        self.b.on_close_result(now, ok, why, arg['request_id'])
        return out


class Base(unittest.TestCase):
    def make(self, **kw):
        self.b = CommandBinder(Config(issuer_id=9), random.Random(1))
        self.e = CloseEdge(self.b, **kw)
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

    def armed(self, rid='r1'):
        self.assertEqual(self.b.operator_open(self.t, rid), 'OK')
        self.step(25)
        self.assertEqual(self.b.state, STANDBY)
        self.assertEqual(self.e.hb['state'], 2)


class CloseTest(Base):
    def test_expired_armed_session_is_closed_without_latch(self):
        self.make()
        self.armed()
        self.assertEqual(self.b.withdraw_open(self.t, 'r1'), 'CLOSING')
        self.assertEqual(self.b.snapshot(self.t)['binder_state'], 'CLOSING')
        self.step(10)
        self.assertEqual((self.b.state, self.b.reason), (HOLD, 'SESSION_CLOSED'))
        self.assertEqual(self.b.last_close['result'], 'CONFIRMED')
        self.assertIsNone(self.b.closing)
        self.step(300)                                                    # 6 s: 래치 없음
        self.assertEqual(self.e.hb['state'], 0)
        self.assertEqual(self.b.operator_open(self.t, 'r2'), 'OK')        # 새 요청은 새 세션으로

    def test_zero_only_and_no_approval_while_closing(self):
        self.make(close_works=False)                                     # Edge가 닫지 못함
        self.armed()
        self.b.withdraw_open(self.t, 'r1')
        self.e.sent.clear()
        out = self.step(50, auth='a1', vx=0.1)                            # 1 s: 승인 요청·비영 속도 없음
        self.assertNotIn('approve_drive', [k for k, _ in out])
        self.assertTrue(self.e.sent and all(x['vx'] == 0.0 and x['wz'] == 0.0 for x in self.e.sent))
        reqs = [k for k, _ in out if k == 'close_session']
        self.assertGreaterEqual(len(reqs), 2)                             # 0.5 s 간격 재요청
        self.assertLessEqual(len(reqs), 3)

    def test_unconfirmed_close_stops_sending_and_blocks_new_sessions(self):
        self.make(close_works=False)
        self.armed()
        self.b.withdraw_open(self.t, 'r1')
        self.step(160)                                                    # 3.2 s > close_confirm_s
        self.assertEqual((self.b.state, self.b.reason), (HOLD, 'CLOSE_UNCONFIRMED'))
        self.assertEqual(self.b.closing['phase'], 'UNCONFIRMED')
        self.e.sent.clear()
        self.step(10)
        self.assertEqual(self.e.sent, [])                                 # 송신 중단 → Edge 자체 시간초과·래치(기존 독립 정지)
        self.assertEqual(self.b.operator_open(self.t, 'r2'), 'CLEANUP_PENDING')
        self.step(250)                                                    # 송신 중단 뒤 2 s → TIMEOUT, 다시 2 s → LATCH
        self.assertEqual(self.e.hb['state'], 5)
        self.assertIsNone(self.b.closing)
        self.assertEqual(self.b.last_close['result'], 'LATCHED')          # 래치는 풀지 않는다(로컬 reset 필요)

    def test_lost_replies_still_confirm_by_heartbeat(self):
        self.make(answer=False)
        self.armed()
        self.b.withdraw_open(self.t, 'r1')
        self.step(10)
        self.assertEqual(self.b.reason, 'SESSION_CLOSED')
        self.assertIsNone(self.b.last_close['edge_reply'])

    def test_duplicate_requests_are_idempotent(self):
        self.make()
        self.armed()
        self.b.withdraw_open(self.t, 'r1')
        arg = None
        for kind, a in self.b.tick(self.t + 0.001):
            if kind == 'close_session':
                arg = a
        self.assertIsNotNone(arg)
        ep = self.e.hb['fault_epoch']
        self.assertEqual(self.e.close(arg), (True, 'SESSION_CLOSED'))
        self.assertEqual(self.e.close(arg), (True, 'ALREADY_CLOSED'))
        self.assertEqual(self.e.hb['fault_epoch'], ep + 1)

    def test_late_reply_for_other_request_is_ignored(self):
        self.make(close_works=False)
        self.armed()
        self.b.withdraw_open(self.t, 'r1')
        self.b.on_close_result(self.t, True, 'SESSION_CLOSED', 'old-request')
        self.assertIsNone(self.b.closing['edge_reply'])
        self.assertEqual(self.b.counters.get('late_close_reply_ignored'), 1)
        self.b.on_close_result(self.t, True, 'SESSION_CLOSED', 'r1')      # 응답만으로는 확인하지 않는다
        self.assertIsNotNone(self.b.closing)

    def test_old_or_stale_heartbeat_does_not_confirm(self):
        self.make(close_works=False)
        self.armed()
        self.b.withdraw_open(self.t, 'r1')
        tok = self.b.closing['token']
        self.b.on_heartbeat(self.t, tok, self.e.hb['generation'], self.e.hb['session_id'], 0, 'SESSION_CLOSED', BOOT, 3)   # 옛 토큰
        self.b.tick(self.t)
        self.assertIsNotNone(self.b.closing)
        self.b.on_heartbeat(self.t - 1.0, tok + 5, self.e.hb['generation'], self.e.hb['session_id'], 0, 'X', BOOT, 3)    # 늙은 수신
        self.b.tick(self.t)
        self.assertIsNotNone(self.b.closing)

    def test_edge_reboot_resolves_cleanup(self):
        self.make(close_works=False)
        self.armed()
        self.b.withdraw_open(self.t, 'r1')
        self.e.hb['boot_id'] = BOOT + 1
        self.step(2)
        self.assertEqual(self.b.last_close['result'], 'EDGE_REBOOTED')
        self.assertEqual(self.b.state, HOLD)

    def test_session_in_use_by_approval_is_not_closed(self):
        self.make()
        self.armed()
        self.step(5, auth='a1', vx=0.1)
        self.assertEqual(self.b.withdraw_open(self.t, 'r1'), 'IN_USE')
        self.assertIsNone(self.b.closing)

    def test_pre_arm_withdraw_needs_no_close(self):
        self.make()
        self.assertEqual(self.b.operator_open(self.t, 'r1'), 'OK')
        self.assertEqual(self.b.withdraw_open(self.t, 'r1'), 'WITHDRAWN')
        self.assertNotIn('close_session', [k for k, _ in self.step(20)])


class GateViewTest(unittest.TestCase):
    def test_closing_binder_is_not_ready_and_blocks_arm(self):
        g = GoalGate()
        g.update(state(edge={'binder': 'CLOSING', 'binder_reason': 'CLOSING_ARMED_SESSION'}), 100.0)
        self.assertTrue(any('EDGE_NOT_READY:CLOSING' in x for x in g.snapshot()['block_reasons']))

    def test_closed_hold_is_normal_waiting_but_unconfirmed_is_blocked(self):
        g = GoalGate()
        g.update(state(edge={'binder': 'HOLD', 'binder_reason': 'SESSION_CLOSED'}), 100.0)
        self.assertFalse([x for x in g.snapshot()['block_reasons'] if 'SESSION_CLOSED' in x])
        g.update(state(edge={'binder': 'HOLD', 'binder_reason': 'CLOSE_UNCONFIRMED'}), 100.1)
        self.assertTrue([x for x in g.snapshot()['block_reasons'] if 'CLOSE_UNCONFIRMED' in x])


if __name__ == '__main__':
    unittest.main(verbosity=2)
