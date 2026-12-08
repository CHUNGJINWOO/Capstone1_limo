"""운영자 복구(R)의 연결부 시험 — central_net·central_local의 **실제 함수**를 노드 없이 가짜 self로 부른다(test_clock_channel과 같은 방식).

실제로 쓰는 것: RecoveryController, ClockMonitorThread·ClockGate(합성 시계), CommandBinder, StagingGuard, central_net의
  recovery_view·recovery_tick·recovery_run·on_recover_request·clock_tick·handle_local·publish_cmd·clock_ok, central_local의 apply_recover_marker.
가짜인 것: ROS 노드·토픽·서비스, IPC 링크, Edge Gate(아래 FakeEdge가 세션 열기·무장·종료에 답하는 흉내만 낸다), 시계 수신 채널.
필요: rclpy·limo_dist_msgs를 **import만** 한다(노드·참가자를 만들지 않는다). 없으면 건너뛴다.
한계: 실제 DDS·Edge Gate(C++)·Fence·게이트 노드·탐색기는 여기서 검증하지 않는다.
"""
import json
import secrets
import sys
import tempfile
import time
import types
import unittest
from pathlib import Path

CAND = Path(__file__).resolve().parents[1] / 'candidate'
for p in ('clock_sync', 'gate', 'edge_link'):
    sys.path.insert(0, str(CAND / p))
sys.path.insert(0, str(Path(__file__).resolve().parent))

try:
    import central_net
    import central_local
    HAVE_ROS = True
except ImportError as exc:                                   # ROS 환경을 source하지 않은 실행
    HAVE_ROS, WHY = False, str(exc)

import clock_link                                               # noqa: E402
import clock_recovery as cr                                     # noqa: E402
from d2_staging_guard import Config as GuardConfig, StagingGuard    # noqa: E402
from d5_command_binder import CommandBinder                         # noqa: E402
from test_clock_recovery import EdgeClock, good_attest              # noqa: E402

REASON = 'CLOCK_OFFSET_EXCEEDS_LIMIT'
FAST = dict(enabled=True, n_ok=4, ok_span_s=1.5, gap_s=3.0, max_per_run=2, quiet_twist_s=0.5)   # 시험 전용 짧은 값(실차는 승인값 미만 거부)


class FakeEdge:
    """Edge Command Gate 흉내: 세션 열기 → 0속도 무장 → close_session이면 세션 삭제·fault_epoch+1. 하트비트를 결속기에 준다."""

    def __init__(self, binder):
        self.b, self.state, self.session, self.gen, self.fault_epoch, self.token, self.boot = binder, 0, 0, 0, 3, 100, 7
        self.closes, self.cmds, self.ignore_close, self.approved = [], [], False, False

    def heartbeat(self, now):
        self.token += 1
        self.b.on_heartbeat(now, self.token, self.gen, self.session, self.state, '', self.boot, self.fault_epoch, self.approved, 0)

    def act(self, now, kind, arg):
        if kind == 'open_session':
            self.session, self.gen, self.state = arg, self.gen + 1, 1
            self.b.on_open_result(now, True, self.gen, 555)
        elif kind == 'send':
            self.cmds.append((arg['vx'], arg['wz'], arg['session_id']))
            if self.state == 1 and arg['session_id'] == self.session:
                self.state = 3                               # 실제 Edge Gate: 무장되면 DRIVING(승인 없으면 0 속도만) — e1b 기록
        elif kind == 'close_session':
            self.closes.append(arg['request_id'])
            if not self.ignore_close and arg['session_id'] == self.session:
                self.session, self.state, self.fault_epoch = 0, 0, self.fault_epoch + 1
                self.b.on_close_result(now, True, 'CLOSED', arg['request_id'])


@unittest.skipUnless(HAVE_ROS, 'rclpy·limo_dist_msgs import 불가(ROS 환경 필요)')
class NetGlueTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        d = self.tmp.name
        self.cctl, self.ectl = d + '/c.json', d + '/e.json'
        for p in (self.cctl, self.ectl):
            with open(p, 'w') as f:
                json.dump({}, f)
        key = secrets.token_bytes(32)
        self.mon = clock_link.ClockMonitorThread('limo-01', key, clock_link.ChronySource('synthetic:' + self.cctl, True))
        self.edge_clock = EdgeClock(self.mon, key, self.ectl)
        self.edge_clock.m = types.SimpleNamespace(due_probe=lambda: None, on_edge_health=self.mon.on_edge_health,
                                                  on_probe_reply=self.mon.on_probe_reply)     # 프로브는 clock_tick이 보낸다
        CN = central_net.CentralNet
        f = types.SimpleNamespace(clock=self.mon, clock_gate=clock_link.ClockGate(), sensor_block=None, events=[], sent=[],
                                  a=types.SimpleNamespace(supervision=False, sim_clock=False), trace_on=False, sup_token=None,
                                  latch_status=None, nonzero_twist_t=None, last_session='x', statuses=0)
        f.recovery = cr.RecoveryController(cr.RecoveryConfig(**FAST))
        f.guard = StagingGuard(GuardConfig())
        f.binder = CommandBinder()
        self.edge = FakeEdge(f.binder)
        f.channel = types.SimpleNamespace(poll=lambda: None, latched=None, snapshot=lambda: {})
        f.link = types.SimpleNamespace(connected=True, send=lambda ch, data: f.sent.append(ch))
        f.probe_pub = types.SimpleNamespace(publish=self.on_probe)
        f.revokes = []
        f.revoke_cli = types.SimpleNamespace(service_is_ready=lambda: True, call_async=f.revokes.append)
        f.get_logger = lambda: types.SimpleNamespace(warn=lambda *a: None, info=lambda *a: None, error=lambda *a: None)
        f.event = lambda kind, **kw: f.events.append({'event': kind, **kw})
        f.status = lambda: setattr(f, 'statuses', f.statuses + 1)
        f.now_edge_ns = time.time_ns
        f.test_fault_mode = lambda name: ''
        for name in ('clock_ok', 'recovery_view', 'recovery_tick', 'recovery_run', 'on_recover_request', 'clock_tick', 'revoke_local'):
            setattr(f, name, (lambda n: lambda *a: getattr(CN, n)(f, *a))(name))
        f.run_binder = self.run_binder
        self.f, self.CN = f, CN
        self.mon.start()

    def tearDown(self):
        self.mon.close()
        self.tmp.cleanup()

    def on_probe(self, msg):
        e = self.edge_clock
        if e.silent:
            return
        r = clock_link.probe_reply(msg.data, 'limo-01', e.boot, e.bias, e.key, time.monotonic_ns(), time.time_ns(), session_id=e.session)
        if e.delay_s:
            time.sleep(e.delay_s)
        self.mon.on_probe_reply(r, time.monotonic_ns(), time.time_ns())

    def run_binder(self, now):
        for kind, arg in self.f.binder.tick(now):
            self.edge.act(now, kind, arg)

    def step(self):
        """central_net.tick()의 순서 그대로: (Edge 하트비트 수신) → 시계 판정 → 복구 한 걸음 → 결속기."""
        now = time.monotonic()
        self.edge_clock.step()
        self.edge.heartbeat(now)
        self.f.guard.on_heartbeat(now, time.time_ns(), self.edge.boot, self.edge.state)
        self.f.clock_tick()
        self.f.recovery_tick(time.monotonic())
        self.run_binder(time.monotonic())

    def spin(self, seconds, until=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.step()
            if until and until():
                return True
            time.sleep(0.01)
        return False

    def names(self):
        return [e['event'] for e in self.f.events]

    def to_latched_with_open_session(self):
        f = self.f
        self.assertTrue(self.spin(5.0, lambda: f.clock_gate.ok), f.clock_gate.reason)
        self.CN.handle_local(f, central_net.wire.OPERATOR, json.dumps({'op': 'open', 'request': 'arm-1'}).encode(), time.monotonic_ns())
        self.assertTrue(self.spin(3.0, lambda: f.binder.state == 'STANDBY'), f.binder.reason)
        self.assertTrue(f.guard.connected)
        self.epoch0, self.session0 = f.guard.epoch, self.mon.session_id
        self.edge_clock.delay_s = 0.06                               # 왕복 시간 급등 한 번
        self.assertTrue(self.spin(3.0, lambda: f.clock_gate.latched is not None))
        self.edge_clock.delay_s = 0.0
        self.assertEqual(f.clock_gate.latched, REASON)
        self.assertIsNotNone(f.latch_status)
        self.assertEqual(f.guard.block, 'CLOCK_' + REASON)

    def request(self, rid=None, **attest):
        rid = rid or secrets.token_hex(6)
        self.CN.handle_local(self.f, central_net.wire.OPERATOR, json.dumps(
            {'op': 'clock_recover', 'request': rid, 'reason': REASON, 'attest': good_attest(**attest)}).encode(), time.monotonic_ns())
        return rid

    def test_full_recovery_through_real_functions(self):
        f = self.f
        self.to_latched_with_open_session()
        # 래치 직후: 세션은 열려 있지만(0 속도만) 요청은 '아직 안정되지 않음'으로 거부된다
        self.request()
        self.assertEqual(f.events[-1]['event'], 'clock_recover_rejected')
        self.assertTrue(f.events[-1]['code'].startswith('RECOVER_NOT_STABLE'), f.events[-1])
        self.assertTrue(self.spin(6.0, lambda: f.recovery.stability.stable(f.recovery.cfg, time.monotonic())))
        old_session_id, old_fault_epoch = f.binder.session_id, self.edge.fault_epoch
        rid = self.request()
        self.assertIn('clock_recover_begin', self.names())
        self.assertTrue(f.recovery.recovering)
        self.assertFalse(f.clock_ok())
        # 순서 확인: Edge 닫힘이 확인되기 전에는 감시 세대를 바꾸지 않는다
        self.assertEqual(self.mon.session_id, self.session0)
        self.assertTrue(self.spin(5.0, lambda: 'clock_recover_generation' in self.names()), self.names())
        self.assertEqual(self.edge.closes[0], rid)
        self.assertEqual((self.edge.state, self.edge.session), (0, 0))               # Edge: 세션 없음
        self.assertEqual(self.edge.fault_epoch, old_fault_epoch + 1)                 # 옛 승인은 STALE_FAULT_EPOCH가 된다
        self.assertEqual(f.binder.state, 'HOLD')
        self.assertNotEqual(self.mon.session_id, self.session0)
        # 새 세대가 정상에 도달하기 전: 복구 중, 센서 차단 유지, 비영 속도·권한·세션 열기 모두 거부
        if not f.clock_gate.ok:
            self.assertEqual(f.guard.block, 'CLOCK_' + REASON)
        self.assertTrue(self.spin(6.0, lambda: 'clock_recover_done' in self.names()), (self.names(), f.clock_gate.reason))
        order = [n for n in self.names() if n.startswith('clock_recover_')]
        want = ['clock_recover_begin', 'clock_recover_close', 'clock_recover_edge_closed', 'clock_recover_generation', 'clock_recover_done']
        self.assertEqual([n for n in order if n in want][-5:], want)
        # 복구 직후 상태: 시계 근거 정상, 센서 새 세대, **주행 권한 없음**
        self.assertFalse(f.recovery.recovering)
        self.assertTrue(f.clock_ok())
        self.assertEqual(f.guard.epoch, self.epoch0 + 1)
        self.assertIsNone(f.guard.block)
        self.assertEqual(f.guard.count['epoch_start_CLOCK_RECOVER'], 1)
        snap = f.binder.snapshot(time.monotonic())
        self.assertEqual(snap['binder_state'], 'HOLD')
        self.assertIsNone(snap['active_authorization_id'])
        self.assertEqual(f.recovery.counters['succeeded'], 1)
        self.assertIsNone(f.latch_status)
        # 옛 승인·옛 속도가 늦게 와도 0만 나간다(세션이 없어 명령 자체가 없다)
        n = len(self.edge.cmds)
        self.CN.handle_local(f, central_net.wire.AUTHORITY, json.dumps({'authorize': True, 'authorization_id': 'old', 'boot_id': 7,
                                                                        'fault_epoch': old_fault_epoch}).encode(), time.monotonic_ns())
        self.CN.handle_local(f, central_net.wire.TWIST, json.dumps({'vx': 0.1, 'wz': 0.0}).encode(), time.monotonic_ns())
        self.spin(0.5)
        self.assertEqual([c for c in self.edge.cmds[n:] if c[:2] != (0.0, 0.0)], [])
        self.assertEqual(f.binder.state, 'HOLD')
        # 새 세션은 새 난수 ID로만 열린다(운영자의 새 arm이 있어야 한다)
        self.CN.handle_local(f, central_net.wire.OPERATOR, json.dumps({'op': 'open', 'request': 'arm-2'}).encode(), time.monotonic_ns())
        self.assertTrue(self.spin(3.0, lambda: f.binder.state == 'STANDBY'))
        self.assertNotEqual(f.binder.session_id, old_session_id)
        # 복구 뒤의 초과 표본은 즉시 다시 래치된다. 60 s(시험 3 s) 안이므로 '복구 뒤 재장애'로 따로 센다
        self.edge_clock.delay_s = 0.06
        self.assertTrue(self.spin(3.0, lambda: f.clock_gate.latched is not None))
        self.edge_clock.delay_s = 0.0
        self.spin(0.2)
        self.assertEqual(f.recovery.counters['refault_after_recover'], 1)
        self.assertEqual(f.recovery.counters['latches'], 2)

    def test_twist_seen_blocks_request_and_zero_twist_does_not(self):
        f = self.f
        self.to_latched_with_open_session()
        self.spin(3.0, lambda: f.recovery.stability.stable(f.recovery.cfg, time.monotonic()))
        self.CN.handle_local(f, central_net.wire.TWIST, json.dumps({'vx': 0.0, 'wz': 0.0}).encode(), time.monotonic_ns())
        self.assertIsNone(f.nonzero_twist_t)
        self.CN.handle_local(f, central_net.wire.TWIST, json.dumps({'vx': 0.05, 'wz': 0.0}).encode(), time.monotonic_ns())
        self.request()
        self.assertEqual(f.events[-1]['code'], 'RECOVER_TWIST_NOT_QUIET')

    def test_edge_not_closing_fails_and_latch_stays(self):
        f = self.f
        self.to_latched_with_open_session()
        self.spin(6.0, lambda: f.recovery.stability.stable(f.recovery.cfg, time.monotonic()))
        self.edge.ignore_close = True                                # Edge가 close_session에 답하지 않는다
        f.recovery.cfg.t_close_s = 1.0
        self.request()
        self.assertTrue(self.spin(6.0, lambda: 'clock_recover_failed' in self.names()), self.names())
        self.assertEqual(f.clock_gate.latched, REASON)               # 풀린 적 없다
        self.assertEqual(self.mon.session_id, self.session0)         # 세대도 바꾸지 않았다
        self.assertFalse(f.clock_ok())
        self.assertEqual(f.guard.epoch, self.epoch0)
        self.assertEqual(f.recovery.counters['failed'], 1)

    def test_spike_in_new_generation_fails_recovery_and_relatches(self):
        f = self.f
        self.to_latched_with_open_session()
        self.spin(6.0, lambda: f.recovery.stability.stable(f.recovery.cfg, time.monotonic()))
        f.recovery.cfg.t_rec_s = 2.0                                 # 시한은 세대 교체 순간에 정해지므로 요청 전에 줄여 둔다
        self.request()
        self.assertTrue(self.spin(5.0, lambda: 'clock_recover_generation' in self.names()))
        self.edge_clock.silent = True                                # 새 세대가 정상이 되기 전에 Edge 시계 보고·프로브 응답이 끊긴다
        self.assertTrue(self.spin(8.0, lambda: 'clock_recover_failed' in self.names()), self.names())
        self.assertIsNotNone(f.clock_gate.latched)                   # 다시 래치(원래 사유)
        self.assertFalse(f.clock_ok())
        self.assertEqual(f.guard.epoch, self.epoch0)                 # 센서 세대는 시작하지 않았다
        self.assertTrue(str(f.guard.block).startswith('CLOCK_'))
        self.assertEqual(f.binder.state, 'HOLD')

    def test_guard_epoch_failure_relatches_immediately_and_records_failed(self):
        """[검토 ①] finish에서 센서 새 세대를 시작하지 못하면: 같은 호출 안에서 다시 래치·판정 갱신(clock_ok 거짓), 결과 FAILED."""
        f = self.f
        self.to_latched_with_open_session()
        self.spin(6.0, lambda: f.recovery.stability.stable(f.recovery.cfg, time.monotonic()))
        self.request()
        self.assertTrue(self.spin(5.0, lambda: 'clock_recover_generation' in self.names()))
        f.guard.recover_epoch = lambda *a: False                     # 새 세대 시작 실패를 주입
        seen = []
        real_run = f.recovery_run

        def run(now, actions):                                       # finish 동작이 끝난 **직후**(다음 타이머 전)의 판정을 본다
            real_run(now, actions)
            if any(a[0] == 'finish' for a in actions):
                seen.append((f.clock_ok(), f.clock_gate.latched))
        f.recovery_run = run
        self.assertTrue(self.spin(6.0, lambda: bool(seen)), self.names())
        self.assertEqual(seen[0], (False, 'CLOCK_RECOVER_GUARD_EPOCH_FAILED'))
        self.assertEqual(f.recovery.last_result['outcome'], 'FAILED')
        self.assertEqual((f.recovery.counters['succeeded'], f.recovery.counters['failed']), (0, 1))
        self.assertEqual(f.guard.epoch, self.epoch0)
        self.assertNotIn('CLOCK_RECOVER_GUARD_EPOCH_FAILED', cr.ELIGIBLE_REASONS)      # 이 래치는 재시작 전용
        # [재검토 R1] 기록에 '성공' 사건이 남지 않는다: 완료 사건 0건, 실패 사건 1건
        self.spin(0.5)
        self.assertNotIn('clock_recover_done', self.names())
        self.assertEqual(self.names().count('clock_recover_failed'), 1)

    def test_done_event_exactly_once_on_success(self):
        f = self.f
        self.to_latched_with_open_session()
        self.spin(6.0, lambda: f.recovery.stability.stable(f.recovery.cfg, time.monotonic()))
        self.request()
        self.assertTrue(self.spin(8.0, lambda: 'clock_recover_done' in self.names()), self.names())
        self.spin(0.5)
        self.assertEqual(self.names().count('clock_recover_done'), 1)
        self.assertNotIn('clock_recover_failed', self.names())
        self.assertEqual(f.revokes, [])                                                # 정상 복구에서는 따로 철회를 보내지 않는다

    def test_foreign_edge_approval_during_recovery_aborts_and_sends_revoke_once(self):
        """[재검토 L1] 복구 중 Edge에 승인이 나타나면(결속기가 낸 것이 아님) 중단하고 승인 철회를 한 번 보낸다."""
        f = self.f
        self.to_latched_with_open_session()
        self.spin(6.0, lambda: f.recovery.stability.stable(f.recovery.cfg, time.monotonic()))
        self.edge_clock.silent = True                                # 새 세대가 정상이 되기 전 상태를 유지시킨다
        f.recovery.cfg.t_rec_s = 5.0
        self.request()
        self.assertTrue(self.spin(5.0, lambda: 'clock_recover_generation' in self.names()), self.names())
        self.edge.approved = True                                    # 다른 호출자의 승인
        self.assertTrue(self.spin(3.0, lambda: 'clock_recover_failed' in self.names()), self.names())
        fail = [e for e in f.events if e['event'] == 'clock_recover_failed'][0]
        self.assertTrue(fail['code'].startswith('RECOVER_ABORT_EDGE_APPROVAL_APPEARED'), fail)
        self.spin(0.5)
        self.assertEqual(len(f.revokes), 1)
        self.assertEqual(self.names().count('clock_recover_revoke_sent'), 1)
        self.assertNotIn('clock_recover_done', self.names())
        self.assertFalse(f.clock_ok())

    def test_edge_heartbeat_loss_during_wait_ok_fails(self):
        """[검토 ④] 세대 교체 뒤 Edge 하트비트가 끊기면(시계 증거는 계속 와도) 성공으로 끝나지 않는다."""
        f = self.f
        self.to_latched_with_open_session()
        self.spin(6.0, lambda: f.recovery.stability.stable(f.recovery.cfg, time.monotonic()))
        self.request()
        self.assertTrue(self.spin(5.0, lambda: 'clock_recover_generation' in self.names()))
        # 링크 단절: Edge 하트비트와 시계 증거가 함께 끊긴다. 하트비트 한도(0.5 s)가 새 세대 시한(10 s)보다 먼저 걸려야 한다.
        # (시계 증거만 계속 오면 새 세대가 0.5 s 안에 정상이 되어 하트비트 나이가 한도에 닿기 전에 끝날 수 있다 — 그건 정상 성공이다.)
        self.edge.heartbeat = lambda now: None
        self.edge_clock.silent = True
        t0 = time.monotonic()
        self.assertTrue(self.spin(6.0, lambda: 'clock_recover_failed' in self.names()), self.names())
        fail = [e for e in f.events if e['event'] == 'clock_recover_failed'][0]
        self.assertTrue(fail['code'].startswith('RECOVER_ABORT_EDGE_LINK_DOWN'), fail)
        self.assertLess(time.monotonic() - t0, 2.0)                  # 시한(10 s)을 기다리지 않고 바로 중단
        self.assertFalse(f.clock_ok())
        self.assertEqual(f.recovery.counters['succeeded'], 0)

    def test_disabled_feature_changes_nothing(self):
        """T11의 일부: 기능을 켜지 않으면 요청은 거부되고 래치·세대·세션은 그대로다."""
        f = self.f
        f.recovery = cr.RecoveryController(cr.RecoveryConfig())      # enabled=False(기본)
        self.to_latched_with_open_session()
        self.spin(3.0)
        self.request()
        self.assertEqual(f.events[-1]['code'], 'RECOVER_DISABLED')
        self.assertEqual((f.clock_gate.latched, self.mon.session_id, f.guard.epoch), (REASON, self.session0, self.epoch0))
        self.assertEqual(self.edge.closes, [])


@unittest.skipUnless(HAVE_ROS, 'rclpy import 불가(ROS 환경 필요)')
class LocalMarkerTest(unittest.TestCase):
    def local(self):
        f = types.SimpleNamespace(clock_gate=clock_link.ClockGate(), net_clock_latched='CLOCK_OFFSET_EXCEEDS_LIMIT', recover_seq=0, logs=[])
        f.get_logger = lambda: types.SimpleNamespace(warn=f.logs.append)
        f.clock_gate.latch('CLOCK_OFFSET_EXCEEDS_LIMIT')
        return f

    def mark(self, f, cs):
        central_local.CentralLocal.apply_recover_marker(f, cs)

    def test_marker_resets_only_with_matching_new_session(self):
        sid = 'a' * 16
        f = self.local()
        self.mark(f, {'hb': {'central_session_id': sid}})                                    # 표식 없음
        self.mark(f, {'recover': {'recover_seq': 1, 'session': sid}, 'hb': None})            # 새 세대 상태가 아직 없다
        self.mark(f, {'recover': {'recover_seq': 1, 'session': sid}, 'hb': {'central_session_id': 'b' * 16}})   # 다른 세션의 상태
        self.mark(f, {'recover': {'recover_seq': 0, 'session': sid}, 'hb': {'central_session_id': sid}})        # 순번이 늘지 않음
        self.mark(f, {'recover': {'recover_seq': '1', 'session': sid}, 'hb': {'central_session_id': sid}})
        self.mark(f, {'recover': {'recover_seq': 1, 'session': 'short'}, 'hb': {'central_session_id': 'short'}})
        self.assertEqual((f.clock_gate.latched, f.net_clock_latched, f.recover_seq), ('CLOCK_OFFSET_EXCEEDS_LIMIT',) * 2 + (0,))
        self.mark(f, {'recover': {'recover_seq': 1, 'session': sid}, 'hb': {'central_session_id': sid}})
        self.assertEqual((f.clock_gate.latched, f.net_clock_latched, f.recover_seq), (None, None, 1))
        self.assertFalse(f.clock_gate.ok)                             # 풀렸을 뿐, 새 세대의 정상 상태가 와야 정상
        self.mark(f, {'recover': {'recover_seq': 1, 'session': sid}, 'hb': {'central_session_id': sid}})   # 같은 표식 재수신: 다시 풀지 않는다
        f.clock_gate.latch('X')
        self.mark(f, {'recover': {'recover_seq': 1, 'session': sid}, 'hb': {'central_session_id': sid}})
        self.assertEqual(f.clock_gate.latched, 'X')

    def test_after_marker_old_session_status_relatches(self):
        sid = 'a' * 16
        f = self.local()
        self.mark(f, {'recover': {'recover_seq': 1, 'session': sid}, 'hb': {'central_session_id': sid}})
        f.clock_gate.feed({'central_session_id': 'c' * 16, 'seq': 99, 'ok': True}, time.monotonic_ns())
        self.assertEqual(f.clock_gate.latched, 'SYNC_MONITOR_RESTARTED')


if __name__ == '__main__':
    unittest.main()
