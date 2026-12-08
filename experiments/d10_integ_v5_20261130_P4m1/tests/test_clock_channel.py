"""4C 연결부(clock_channel, central_net의 장애 처리) 단위 시험. ROS 통신 없음(노드 생성 없음, 로컬 socketpair만).

실제 ClockMonitorThread·ClockGate와 시험 대역 해석기·결속(clock_frames.py)을 쓴다. 확인 대상은 '연결부가 계약대로 닫고 전달하는가'이며
결속 규칙 자체나 C++ 수신부의 검증이 아니다. 시험 임시 소켓 파일은 TMPDIR 아래에 만들고 지우지 않는다.
"""
import json
import os
import secrets
import socket
import subprocess
import sys
import tempfile
import time
import types
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
for p in ('candidate/clock_sync', 'candidate/gate', 'candidate/edge_link'):
    sys.path.insert(0, str(ROOT / p))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import central_net                                              # noqa: E402
import deploy_guard                                             # noqa: E402
from sync_monitor import sign_clock_health                      # noqa: E402
import clock_channel                                            # noqa: E402
import clock_link                                               # noqa: E402
from clock_frames import (PATH, Decision, FakeBinding, FakeDecoder, FrameError, decode_heartbeat, heartbeat_payload,   # noqa: E402
                          pack)

CN = central_net.CentralNet
GID = bytes(range(1, 25))


class Base(unittest.TestCase):
    def setUp(self):
        d = tempfile.mkdtemp(prefix='t4c-chan-')
        self.ctl = d + '/clock.json'
        Path(self.ctl).write_text('{}')
        self.key = secrets.token_bytes(32)
        self.source = clock_link.ChronySource('synthetic:' + self.ctl, True)
        self.mon = clock_link.ClockMonitorThread('limo-01', self.key, clock_link.ChronySource('synthetic:' + self.ctl, True))
        self.mon._central_sample(self.source.sample()[0], 0)
        self.session, self.seq, self.frame_seq = secrets.token_hex(8), 0, 0
        self.events, self.faults, self.socks = [], [], []
        self.now = None

    def tearDown(self):
        self.mon.close()
        for s in self.socks:
            s.close()

    def clock(self):
        return self.now if self.now is not None else time.monotonic_ns()

    def channel(self, binding=None, trace=False):
        a, b = socket.socketpair(socket.AF_UNIX, socket.SOCK_STREAM)
        b.setblocking(False)
        self.socks += [a, b]
        self.tx = a
        self.binding = binding or FakeBinding()
        self.ch = clock_channel.ClockChannel(b, FakeDecoder(), self.binding, self.mon, FrameError, decode_heartbeat,
                                             lambda kind, **d: self.events.append(dict(event=kind, **d)),
                                             lambda why, discard: self.faults.append((why, discard)), clock_ns=self.clock, trace=trace)
        return self.ch

    def send(self, kind, payload=b'', gid=bytes(24), rx=None, rx_wall=None):
        self.frame_seq += 1
        self.tx.sendall(pack(kind, self.frame_seq, rx or self.clock(), payload, gid, rx_wall=rx_wall or time.time_ns()))

    def heartbeat(self, rx=None, **kw):
        self.send(3, heartbeat_payload(rx or self.clock(), **kw), rx=rx)

    def health_text(self, bias=0, session=None):
        self.seq += 1
        return clock_link.health_message('edge', 'limo-01', 'boot-e', session or self.session, self.seq, self.source.sample()[0],
                                         bias, self.key)

    def health(self, rx=None, gid=GID, **kw):
        text = self.health_text(**kw)
        self.send(1, text.encode(), gid, rx=rx)
        return text

    def probe_text(self, bias=0):
        self.mon._next_probe = 0.0
        return clock_link.probe_reply(self.mon.due_probe(), 'limo-01', 'boot-e', bias, self.key, time.monotonic_ns(), time.time_ns(),
                                      session_id=self.session)

    def of(self, kind):
        return [e for e in self.events if e['event'] == kind]


class FlowTest(Base):
    def test_accept_then_monitor_then_commit_and_ok(self):
        self.channel()
        self.heartbeat()
        self.health()
        self.send(2, self.probe_text().encode(), GID[:-1] + b'x')
        self.ch.poll()
        order = [c[0] for c in self.binding.calls if c[0] != 'alive']
        self.assertEqual(order, ['stream', 'graph', 'stream', 'check_health', 'commit_health', 'stream', 'check_probe', 'commit_probe'])
        self.assertTrue(self.mon.monitor.evaluate(time.monotonic_ns()).ok)
        self.assertEqual(self.faults, [])

    def test_receive_time_is_passed_through(self):
        self.channel()
        reply = self.probe_text()
        rx, rx_wall = time.monotonic_ns(), time.time_ns()
        text = self.health_text()
        self.send(1, text.encode(), GID, rx=rx, rx_wall=rx_wall)
        self.send(2, reply.encode(), GID, rx=rx, rx_wall=rx_wall)
        time.sleep(0.4)                                           # central_net의 처리가 늦어도
        self.heartbeat()
        self.ch.poll()
        self.assertEqual(self.mon.monitor.edge_sample.rx_mono_ns, rx)
        self.assertEqual((self.mon.monitor.last_probe.t4_c_mono_ns, self.mon.monitor.last_probe.t4_c_wall_ns), (rx, rx_wall))

    def test_monitor_rejection_is_not_committed(self):
        self.channel()
        self.heartbeat()
        text = self.health()
        self.send(1, text.encode(), GID)                          # 같은 순번 재전송: 감시기가 채택하지 않음
        self.ch.poll()
        self.assertEqual(self.binding.of('commit_health'), [1])
        self.assertIn('EDGE_STALE_SEQ', self.mon.rejects())

    def test_discarded_evidence_is_never_applied_later(self):
        verdicts = [Decision(False, 'GRAPH_PENDING'), Decision(True, None)]
        self.channel(FakeBinding(lambda kind, msg, gid: verdicts.pop(0)))
        self.heartbeat()
        self.health()
        self.ch.poll()
        self.assertIsNone(self.mon.monitor.edge_sample)
        self.assertIn('GRAPH_PENDING', self.mon.rejects())
        for _ in range(3):
            self.heartbeat()
            self.ch.poll()
        self.assertIsNone(self.mon.monitor.edge_sample)           # 그래프가 갱신돼도 버린 것은 되살아나지 않는다
        self.health()
        self.ch.poll()
        self.assertEqual(self.mon.monitor.edge_sample.seq, 2)
        self.assertEqual(self.binding.of('commit_health'), [2])

    def test_broken_content_is_dropped_without_latch(self):
        self.channel()
        self.heartbeat()
        for payload in (b'not json', b'[1]', b'\xff\xfe'):
            self.send(1, payload, GID)
        self.ch.poll()
        self.assertEqual((self.faults, self.mon.rejects().get('HEALTH_BAD_JSON')), ([], 3))
        self.assertEqual(self.binding.of('check_health'), [])

    def test_split_bytes(self):
        self.channel()
        data = pack(3, 1, self.clock(), heartbeat_payload(self.clock()))
        for i in range(len(data)):
            self.tx.send(data[i:i + 1])
            self.ch.poll()
        self.assertEqual((self.ch.snapshot()['frames']['heartbeat'], self.faults), (1, []))


class FaultTest(Base):
    def expect(self, reason, discard=True):
        self.ch.poll()
        self.assertEqual(self.faults, [(reason, discard)])
        self.assertEqual(self.ch.latched, reason)

    def test_identity_latch_keeps_estimate_and_stops_everything(self):
        self.channel(FakeBinding(lambda kind, msg, gid: 'EDGE_SESSION_CHANGED' if gid != GID else Decision(True, None)))
        self.heartbeat()
        self.health()
        self.send(2, self.probe_text().encode(), GID)
        self.ch.poll()
        probe = self.mon.monitor.last_probe
        self.send(2, self.probe_text(bias=5_000_000).encode(), bytes(24 * [9]))
        self.send(2, self.probe_text().encode(), GID)
        self.expect('EDGE_SESSION_CHANGED', discard=False)
        self.assertIs(self.mon.monitor.last_probe, probe)         # 공격 응답도, 뒤이은 정상 응답도 반영되지 않는다
        self.health()
        self.ch.poll()
        self.assertEqual(len(self.faults), 1)
        self.assertEqual(self.mon.monitor.edge_sample.seq, 1)

    def test_eof(self):
        self.channel()
        self.heartbeat()
        self.tx.close()
        self.expect(PATH + ':EOF')

    def test_partial_frame_then_eof(self):
        self.channel()
        self.tx.sendall(pack(3, 1, self.clock(), heartbeat_payload(1))[:40])
        self.tx.close()
        self.expect(PATH + ':EOF')

    def test_frame_violation(self):
        for data in (pack(3, 1, 1, version=1), pack(3, 1, 1, magic=b'XXXX'), pack(1, 1, 1, b'x' * 4001, GID)):
            self.faults.clear()
            self.channel()
            self.tx.sendall(data)
            self.expect(PATH + ':FRAME_INVALID')

    def test_unknown_type_zero_gid_and_error_frame(self):
        for kind, payload, gid, reason in ((9, b'', bytes(24), 'FRAME_INVALID'), (1, b'{}', bytes(24), 'FRAME_INVALID'),
                                           (2, b'{}', bytes(24), 'FRAME_INVALID'), (4, b'GRAPH_OVERFLOW', bytes(24), 'INGEST_ERROR')):
            self.faults.clear()
            self.channel()
            self.send(kind, payload, gid)
            self.expect(PATH + ':' + reason)

    def test_queue_overflow_is_a_fault(self):
        self.channel()
        self.heartbeat(dropped=1)
        self.expect(PATH + ':INGEST_ERROR')
        self.assertEqual(self.binding.of('graph'), [])
        self.assertIn('QUEUE_OVERFLOW dropped=1', self.of('clock_channel_fault')[0]['detail'])

    def test_malformed_heartbeat(self):
        for payload in (b'{}', b'{"dropped":-1,"graph":{}}', b'nope'):
            self.faults.clear()
            self.channel()
            self.send(3, payload)
            self.expect(PATH + ':FRAME_INVALID')

    def test_stream_and_graph_reasons_from_binding(self):
        for attr, reason in (('stream_reason', PATH + ':SEQ'), ('graph_reason', PATH + ':GRAPH_MISMATCH')):
            self.faults.clear()
            binding = FakeBinding()
            setattr(binding, attr, reason)
            self.channel(binding)
            self.heartbeat()
            self.expect(reason, discard=True)

    def test_reply_for_another_central_session_is_rejected_before_binding(self):
        self.channel()
        self.heartbeat()
        self.health()
        probe = json.loads(self.probe_text())
        other = sign_clock_health({**{k: v for k, v in probe.items() if k != 'hmac_hex'}, 'central_session_id': 'old'}, self.key)
        self.send(2, json.dumps(other).encode(), GID[:-1] + b'x')
        forged = {**other, 'hmac_hex': '0' * 64}                    # 서명이 틀리면 결속의 인증 실패 경로로 간다
        self.send(2, json.dumps(forged).encode(), GID[:-1] + b'x')
        self.ch.poll()
        self.assertEqual(len(self.binding.of('check_probe')), 1)
        self.assertEqual(self.mon.rejects().get('PROBE_SESSION_MISMATCH'), 1)
        self.assertEqual((self.faults, self.mon.monitor.last_probe), ([], None))

    def test_frames_after_latch_are_recorded_not_applied(self):
        """계측 중에는 닫힌 뒤 도착한 응답을 식별값만 남긴다. 감시기·결속에는 가지 않는다."""
        self.channel(FakeBinding(lambda kind, msg, gid: 'EDGE_SESSION_CHANGED' if gid != GID else Decision(True, None)), trace=True)
        self.heartbeat()
        self.health()
        self.send(2, self.probe_text().encode(), bytes(24 * [9]))      # 래치를 거는 응답
        same_batch = self.probe_text()
        self.send(2, same_batch.encode(), GID)
        self.ch.poll()
        later = self.probe_text()
        self.send(2, later.encode(), GID)
        self.ch.poll()
        drained = [e['t2_mono_ns'] for e in self.of('trace_drained_probe')]
        self.assertEqual(drained, [json.loads(x)['t2_e_mono_ns'] for x in (same_batch, later)])
        self.assertEqual(len(self.binding.of('check_probe')), 1)
        self.assertIsNone(self.mon.monitor.last_probe)

    def test_binding_exception_closes(self):
        def boom(kind, msg, gid):
            raise RuntimeError('x')
        self.channel(FakeBinding(boom))
        self.heartbeat()
        self.health()
        self.expect(PATH + ':INGEST_ERROR')

    def test_error_inside_fault_handler_is_not_swallowed(self):
        self.channel()
        self.ch.on_fault = lambda why, discard: (_ for _ in ()).throw(OSError('handler'))
        self.tx.close()
        with self.assertRaises(OSError):
            self.ch.poll()
        self.assertIsNotNone(self.ch.latched)


class HeartbeatTest(Base):
    def test_no_deadline_before_first_heartbeat_but_nothing_opens(self):
        self.now = 10**12
        self.channel(FakeBinding(lambda kind, msg, gid: Decision(False, 'GRAPH_UNKNOWN')))
        self.health(rx=self.now)
        for _ in range(60):
            self.now += 10**9
            self.ch.poll()
        self.assertEqual(self.faults, [])                          # 시한은 미결정: 임의로 정하지 않는다
        self.assertEqual(len(self.binding.of('alive')), 60)       # 결속의 생존 확인은 계속 부른다(첫 신호 전에는 None)
        self.assertEqual(len(self.of('clock_channel_waiting')), 60)
        self.assertIsNone(self.mon.monitor.edge_sample)
        self.assertFalse(self.mon.monitor.evaluate(time.monotonic_ns()).ok)
        self.heartbeat()
        self.ch.poll()
        first = self.of('clock_channel_first_heartbeat')[0]
        self.assertAlmostEqual(first['since_open_ms'], 60000.0)

    def test_timeout_counts_from_receive_time(self):
        self.now = 10**12
        self.channel()
        rx = self.now - 900_000_000                                # 0.9 s 늦게 처리한 생존 신호
        self.heartbeat(rx=rx)
        self.ch.poll()
        self.assertEqual(self.faults, [])
        self.now = rx + 1_000_000_000                              # 정확히 한도: 아직 아님
        self.ch.poll()
        self.assertEqual(self.faults, [])
        self.now = rx + 1_000_000_001
        self.ch.poll()
        self.assertEqual(self.faults, [(PATH + ':HEARTBEAT_TIMEOUT', True)])

    def test_data_frames_do_not_keep_channel_alive(self):
        self.now = 10**12
        self.channel(FakeBinding(lambda kind, msg, gid: Decision(False, 'x')))
        self.heartbeat()
        self.ch.poll()
        for _ in range(11):
            self.now += 100_000_000
            self.health(rx=self.now)
            self.ch.poll()
        self.assertEqual(self.faults, [(PATH + ':HEARTBEAT_TIMEOUT', True)])

    def test_candidate_limits(self):
        self.assertEqual(clock_channel.CANDIDATE_LIMITS, {
            'heartbeat_timeout_ns': 10**9, 'graph_fresh_ns': 300_000_000, 'hold_ns': 500_000_000, 'frame_max_age_ns': 10**9,
            'frame_future_ns': 50_000_000})
        self.assertEqual((clock_link.CONSUMER_MAX_AGE_S, clock_link.HEALTH_PERIOD_S), (1.0, 0.5))


class CentralNetFaultTest(Base):
    """central_net의 장애 처리 함수를 가짜 self로 실행한다(노드·통신 없음). 실제 ClockMonitorThread·ClockGate를 쓴다."""

    def fake(self):
        f = types.SimpleNamespace(clock=self.mon, clock_gate=clock_link.ClockGate(), sensor_block=None, events=[], revoked=[], sent=[])
        f.guard = types.SimpleNamespace(connected=True, block=None, clock_offset_ns=5, clock_uncertainty_ns=5)
        f.order = []
        f.revoke_local = lambda why: (f.revoked.append(why), f.order.append('revoke'))
        f.run_binder = lambda now: f.order.append('binder')
        f.event = lambda kind, **d: (f.events.append(dict(event=kind, **d)), f.order.append('log'))
        f.status = lambda: (f.sent.append((f.clock_gate.ok, f.clock_gate.latched)), f.order.append('status'))
        return f

    def test_closes_in_the_same_call_and_stays_closed(self):
        f = self.fake()
        reason = PATH + ':EOF'
        CN.on_clock_path_fault(f, reason, True)
        self.assertEqual((f.guard.connected, f.guard.block, f.revoked), (False, 'CLOCK_' + reason, [reason]))
        self.assertEqual((f.guard.clock_offset_ns, f.guard.clock_uncertainty_ns), (None, None))
        self.assertEqual(f.sent, [(False, reason)])
        gate = [e for e in f.events if e['event'] == 'clock_gate']
        self.assertEqual([(e['ok'], e['reason']) for e in gate], [(False, reason)])
        f.clock_gate.feed({'central_session_id': 's', 'seq': 1, 'ok': True, 'reason': 'OK'}, time.monotonic_ns())
        f.clock_gate.check(time.monotonic_ns())
        self.assertFalse(CN.clock_ok(f))                            # 정상 상태가 와도 자동 재승인 없음

    def test_safety_actions_come_before_any_logging(self):
        """기록이 늦거나 막혀도 철회·명령·상태 전달은 이미 끝나 있다."""
        f = self.fake()
        CN.on_clock_path_fault(f, PATH + ':EOF', True)
        self.assertEqual(f.order, ['revoke', 'binder', 'status', 'log'])

    def test_channel_calls_fault_handler_before_logging(self):
        order = []
        self.channel()
        self.ch.on_fault = lambda why, discard: order.append('fault')
        self.ch.event = lambda kind, **d: order.append(kind)
        self.tx.close()
        self.ch.poll()
        self.assertEqual(order, ['fault', 'clock_channel_fault'])

    def test_fault_hooks_only_in_synthetic_test_mode(self):
        os.environ['D5_TEST_DROP_REVOKE'] = 'all'
        try:
            on = types.SimpleNamespace(a=types.SimpleNamespace(allow_synthetic_clock=True))
            off = types.SimpleNamespace(a=types.SimpleNamespace(allow_synthetic_clock=False))
            both = lambda: (CN.test_fault_mode(on, 'D5_TEST_DROP_REVOKE'), CN.test_fault_mode(off, 'D5_TEST_DROP_REVOKE'))
            # D6-HOOK-1(A4): 합성 시계 옵션만으로는 켜지지 않는다. 배포 검사를 통과한 시험 프로파일까지 필요하다.
            with patch.dict(deploy_guard._state, {'checked': False, 'profile': None, 'test_hooks': False}):
                self.assertEqual(both(), ('', ''))
                deploy_guard.enforce('central_net', 'mock', {'allow_synthetic_clock': True}, environ={}, argv=[])
                self.assertEqual(both(), ('all', ''))
            with patch.dict(deploy_guard._state, {'checked': True, 'profile': 'real_drive', 'test_hooks': False}):
                self.assertEqual(both(), ('', ''))
        finally:
            del os.environ['D5_TEST_DROP_REVOKE']

    def test_revocation_drop_applies_only_after_latch(self):
        sent = []
        actions = [('revoke_drive', None), ('send', {'x': 1})]

        def net(mode, latched):
            sent.clear()
            f = types.SimpleNamespace(binder=types.SimpleNamespace(tick=lambda now: list(actions)),
                                      clock_gate=types.SimpleNamespace(latched=latched),
                                      test_fault_mode=lambda name: mode, publish_cmd=lambda arg: sent.append('send'),
                                      revoke_cli=types.SimpleNamespace(service_is_ready=lambda: True,
                                                                       call_async=lambda r: sent.append('revoke')),
                                      event=lambda *a, **k: sent.append('drop_logged'))
            CN.run_binder(f, 1.0)
            return list(sent)
        self.assertEqual(net('', 'R'), ['revoke', 'send'])
        self.assertEqual(net('all', None), ['revoke', 'send'])
        self.assertEqual(net('revoke', 'R'), ['drop_logged', 'send'])
        self.assertEqual(net('all', 'R'), ['drop_logged'])

    def test_first_reason_and_sensor_block_kept(self):
        f = self.fake()
        f.sensor_block = 'SENSOR_PUBLISHER_CHANGED:/scan'
        f.clock_gate.latch('SYNC_MONITOR_EXPIRED')
        CN.on_clock_path_fault(f, PATH + ':EOF', True)
        self.assertEqual((f.clock_gate.latched, f.guard.block), ('SYNC_MONITOR_EXPIRED', None))
        self.assertEqual(f.revoked, ['SYNC_MONITOR_EXPIRED'])

    def test_no_python_process_subscribes_clock_evidence(self):
        """결속을 우회하는 직접 수신 경로가 없다: Central 쪽 Python 어디에도 시계 토픽 구독이 없고, 감시기 입력은 연결부만 부른다."""
        files = [f for f in (ROOT / 'candidate').rglob('*.py') if 'fleet_control' not in f.parts]
        self.assertGreater(len(files), 10)
        callers = set()
        for f in files:
            source = f.read_text()
            self.assertNotRegex(source, r"create_subscription\([^)]*/edge/clock_", f.name)
            self.assertNotIn('clock_subscription', source, f.name)
            if '.on_edge_health(' in source or '.on_probe_reply(' in source:
                callers.add(f.name)
        # clock_link는 감시기(sync_monitor 계열)를, filters는 상위 클래스를 부른다. 연결부의 입력은 clock_channel만 부른다.
        self.assertEqual(callers, {'clock_channel.py', 'clock_link.py', 'filters.py'})


class StartupAndApprovalBlockTest(Base):
    """첫 생존 신호 전의 구동 차단과, 경로 장애 뒤 승인 폐기·자동 재승인 없음. 노드 없이 실제 함수를 가짜 self로 부른다."""

    def net(self):
        from builtin_interfaces.msg import Time
        f = types.SimpleNamespace(clock=self.mon, clock_gate=clock_link.ClockGate(), sensor_block=None, authority=[], opened=[],
                                  commands=[], warnings=[], sup_token=None, a=types.SimpleNamespace(supervision=False))
        f.binder = types.SimpleNamespace(cfg=types.SimpleNamespace(authority_max_age_s=0.5),
                                         on_authority=lambda t, allow, *rest: f.authority.append(allow),
                                         on_twist=lambda *a: None, operator_open=lambda t, request_id='': f.opened.append(t),   # 요청 ID 인자(arm 결속) 추가
                                         operator_close=lambda *a: None)
        f.get_logger = lambda: types.SimpleNamespace(warn=f.warnings.append, info=lambda *a: None)
        f.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=Time))
        f.cmd_pub = types.SimpleNamespace(publish=f.commands.append)
        f.clock_ok = lambda: CN.clock_ok(f)
        return f

    def drive_attempt(self, f):
        wire = central_net.wire
        now = time.monotonic_ns()
        CN.handle_local(f, wire.AUTHORITY, json.dumps({'authorize': True, 'authorization_id': 'a1', 'boot_id': 7,
                                                       'fault_epoch': 1}).encode(), now)
        CN.handle_local(f, wire.OPERATOR, json.dumps({'op': 'open'}).encode(), now)
        CN.publish_cmd(f, {'session_id': 1, 'generation': 1, 'seq': 1, 'echo_token': 1, 'nonce': 1, 'ttl_ms': 100, 'source': 0,
                           'vx': 0.2, 'wz': 0.5})

    def test_blocked_until_first_heartbeat(self):
        self.channel(FakeBinding(lambda kind, msg, gid: Decision(False, 'GRAPH_UNKNOWN')))
        f = self.net()
        self.health()
        self.ch.poll()
        st = self.mon.monitor.emit_status_heartbeat(time.monotonic_ns())
        f.clock_gate.feed(st, st['issued_mono_ns'])
        f.clock_gate.check(time.monotonic_ns())
        self.drive_attempt(f)
        self.assertEqual((f.authority, f.opened), ([False], []))
        m = f.commands[0].twist
        self.assertEqual((m.linear.x, m.angular.z), (0.0, 0.0))
        self.assertIsNone(self.ch.first_heartbeat_ns)

    def test_open_only_when_ok_then_closed_by_path_fault(self):
        f = self.net()
        f.clock_gate.feed({'central_session_id': 's', 'seq': 1, 'ok': True, 'reason': 'OK'}, time.monotonic_ns())
        f.clock_gate.check(time.monotonic_ns())
        self.drive_attempt(f)                                       # 대조: 정상이면 통과한다(위 차단 시험이 공허하지 않음)
        self.assertEqual((f.authority, len(f.opened), f.commands[0].twist.linear.x), ([True], 1, 0.2))
        f.clock_gate.latch(PATH + ':EOF')
        f.clock_gate.check(time.monotonic_ns())
        self.drive_attempt(f)
        self.assertEqual((f.authority, len(f.opened), f.commands[1].twist.linear.x), ([True, False], 1, 0.0))

    def test_gate_drops_approval_and_does_not_rearm(self):
        import test_d5_unit as u
        from goal_gate_core import GoalGate, Policy
        gate = GoalGate(Policy(profile='mock'))
        good = u.state()
        bad = u.state(edge={'clock': {'ok': False, 'reason': PATH + ':EOF', 'latched': True}})
        gate.update(good, 1.0)
        gate.arm_request('op', 'c1', 1.0)
        self.assertIsNotNone(gate.arm, gate.snapshot())
        gate.update(bad, 1.1)
        self.assertIsNone(gate.arm)
        self.assertEqual(gate.authority(), {'authorize': False})
        for i in range(5):
            gate.update(good, 1.2 + i * 0.1)                        # 원인이 사라진 상태가 와도 요청 없이는 다시 승인되지 않는다
        self.assertIsNone(gate.arm)
        self.assertEqual(gate.authority(), {'authorize': False})


class SocketBoundaryTest(unittest.TestCase):
    def test_adopts_only_an_unnamed_unix_stream(self):
        a, b = socket.socketpair(socket.AF_UNIX, socket.SOCK_STREAM)
        os.set_inheritable(b.fileno(), True)
        fd = b.detach()
        s = clock_channel.adopt_socket(fd)
        self.assertFalse(os.get_inheritable(s.fileno()))
        self.assertFalse(s.getblocking())
        self.assertEqual(a.recv(10), b'')                           # 쓰기 방향을 닫았다
        child = subprocess.run(['python3', '-I', '-c', 'import os,sys; os.fstat(%d)' % s.fileno()], capture_output=True, close_fds=False)
        self.assertNotEqual(child.returncode, 0)                    # 자식에게 상속되지 않는다
        s.close()
        a.close()

    def test_refuses_other_descriptors(self):
        name = '\0t4c-' + secrets.token_hex(8)                      # 추상 이름(파일을 만들지 않음). 경로 소켓도 같은 검사에 걸린다
        server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        server.bind(name)
        server.listen(1)
        client = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        client.connect(name)
        accepted, _ = server.accept()
        udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        r, w = os.pipe()
        try:
            for sock in (client, accepted, udp):
                fd = os.dup(sock.fileno())
                with self.assertRaises((ValueError, OSError)):
                    clock_channel.adopt_socket(fd)
            with self.assertRaises(OSError):
                clock_channel.adopt_socket(r)
            for fd in (-1, 0, 2):
                with self.assertRaises(ValueError):
                    clock_channel.adopt_socket(fd)
        finally:
            for s in (server, client, accepted, udp):
                s.close()
            os.close(r)
            os.close(w)


if __name__ == '__main__':
    unittest.main(verbosity=2)
