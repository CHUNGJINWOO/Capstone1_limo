"""통합 연결부(clock_link)와 Gate·central_net의 시계 관련 동작 시험. ROS 통신 없음(central_net 시작 거부 시험만 프로세스를 띄운다).
합성 chrony는 같은 프로세스의 시계를 쓰므로 '두 호스트'의 실제 동기를 검증하지 않는다 — 판정 논리와 만료·래치를 검증한다."""
import json
import os
import secrets
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

CAND = Path(__file__).resolve().parents[1] / 'candidate'
for p in ('clock_sync', 'gate', 'edge_link'):
    sys.path.insert(0, str(CAND / p))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import clock_link                                               # noqa: E402
from chrony_parser import ChronyParseError                      # noqa: E402
from sync_monitor import verify_clock_health_hmac               # noqa: E402


class Edge:
    """edge_clock_reporter가 하는 일을 같은 프로세스에서 흉내 낸다(ROS 없이)."""

    def __init__(self, monitor, key, control):
        self.m, self.key, self.src = monitor, key, clock_link.ChronySource('synthetic:' + control, True)
        self.session, self.seq, self.next_health, self.bias = secrets.token_hex(8), 0, 0.0, 0
        self.alive, self.last_reply = True, None

    def step(self):
        probe = self.m.due_probe()
        if not self.alive:
            return
        now = time.monotonic()
        if now >= self.next_health:
            self.next_health = now + clock_link.HEALTH_PERIOD_S
            try:
                line, self.bias = self.src.sample()
            except ChronyParseError:
                line = None
            if line:
                self.seq += 1
                self.m.on_edge_health(clock_link.health_message('edge', 'limo-01', 'boot-e', self.session, self.seq, line, self.bias, self.key),
                                      time.monotonic_ns())
        if probe:
            r = clock_link.probe_reply(probe, 'limo-01', 'boot-e', self.bias, self.key, time.monotonic_ns(), time.time_ns(),
                                       session_id=self.session)
            if r:
                self.last_reply = r
                self.m.on_probe_reply(r, time.monotonic_ns(), time.time_ns())


class ChainBase(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        d = self.tmp.name
        self.central_ctl, self.edge_ctl, self.hang = d + '/central.json', d + '/edge.json', d + '/hang'
        self.write(self.central_ctl, {})
        self.write(self.edge_ctl, {})
        self.key = secrets.token_bytes(32)

    def tearDown(self):
        if hasattr(self, 'mon'):
            self.mon.close()
        self.tmp.cleanup()

    def write(self, path, d):
        with open(path + '.tmp', 'w') as f:
            json.dump(d, f)
        os.replace(path + '.tmp', path)

    def start(self):
        self.mon = clock_link.ClockMonitorThread('limo-01', self.key, clock_link.ChronySource('synthetic:' + self.central_ctl, True),
                                                 hang_file=self.hang)
        self.gate = clock_link.ClockGate()
        self.edge = Edge(self.mon, self.key, self.edge_ctl)
        self.transitions = []
        self.mon.start()

    def spin(self, seconds, until=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.edge.step()
            st = self.mon.latest()
            if st:
                self.gate.feed(st, st['issued_mono_ns'])
            c = self.gate.check(time.monotonic_ns())
            if c:
                self.transitions.append((time.monotonic(),) + c)
            if until and until():
                return True
            time.sleep(0.01)
        return False

    def up(self):
        self.start()
        self.assertTrue(self.spin(4.0, lambda: self.gate.ok), (self.gate.reason, self.mon.rejects()))

    def fail_after(self, action, within=3.5):
        self.up()
        t = time.monotonic()
        action()
        self.assertTrue(self.spin(within, lambda: not self.gate.ok), 'no failure: ' + self.gate.reason)
        return self.gate.reason, time.monotonic() - t

    def assert_latched(self, restore):
        restore()
        self.spin(2.0)
        self.assertFalse(self.gate.ok, '정상화만으로 다시 열리면 안 된다')
        self.assertIsNotNone(self.gate.latched)


class ClockChainTest(ChainBase):
    def test_reaches_ok_and_offsets_within_budget(self):
        self.up()
        off, unc = self.gate.offsets()
        self.assertLessEqual(abs(off) + unc, 20_000_000)

    def test_constant_offset_inside_budget_ok_outside_blocks(self):
        for bias, ok in ((12_000_000, True), (25_000_000, False)):
            self.write(self.edge_ctl, {'wall_bias_ns': bias})
            self.start()
            self.assertEqual(self.spin(3.0, lambda: self.gate.ok), ok, (bias, self.gate.reason))
            if not ok:
                self.assertIn('OFFSET', self.gate.reason)
                self.assertIsNone(self.gate.latched)          # 한 번도 정상이 아니었으면 래치하지 않고 계속 닫혀 있다
            self.mon.close()

    def test_edge_wall_jump_latches(self):
        reason, _ = self.fail_after(lambda: self.write(self.edge_ctl, {'wall_bias_ns': 30_000_000}))
        self.assertIn(reason, ('EDGE_WALL_STEP_JUMP', 'CLOCK_OFFSET_EXCEEDS_LIMIT'))
        self.assert_latched(lambda: self.write(self.edge_ctl, {}))

    def test_edge_unsynchronised(self):
        reason, _ = self.fail_after(lambda: self.write(self.edge_ctl, {'leap': 'Not synchronised'}))
        self.assertIn('EDGE', reason)
        self.assert_latched(lambda: self.write(self.edge_ctl, {}))

    def test_edge_chronyd_unresponsive_expires(self):
        reason, took = self.fail_after(lambda: self.write(self.edge_ctl, {'unresponsive': True}))
        self.assertIn(reason, ('EDGE_HEALTH_EXPIRED', 'CLOCK_PROBE_EXPIRED'))
        self.assertLess(took, 2.6)
        self.assert_latched(lambda: self.write(self.edge_ctl, {}))

    def test_edge_reporter_gone_expires(self):
        reason, took = self.fail_after(lambda: setattr(self.edge, 'alive', False))
        self.assertIn(reason, ('EDGE_HEALTH_EXPIRED', 'CLOCK_PROBE_EXPIRED'))
        self.assertLess(took, 2.6)

    def test_central_chronyd_error_and_hang(self):
        reason, _ = self.fail_after(lambda: self.write(self.central_ctl, {'unresponsive': True}))
        self.assertEqual(reason, 'CENTRAL_CHRONYD_UNRESPONSIVE')
        self.assert_latched(lambda: self.write(self.central_ctl, {}))

    def test_central_chronyd_silent_hang_expires(self):
        reason, took = self.fail_after(lambda: self.write(self.central_ctl, {'hang': True}), within=4.0)
        self.assertEqual(reason, 'CENTRAL_HEALTH_EXPIRED')
        self.assertLess(took, 2.8)
        self.write(self.central_ctl, {})

    def test_monitor_thread_hang_detected_by_consumer(self):
        reason, took = self.fail_after(lambda: open(self.hang, 'w').close())
        self.assertEqual(reason, 'SYNC_MONITOR_EXPIRED')
        self.assertLess(took, 1.4)
        self.assert_latched(lambda: os.remove(self.hang))

    def test_wrong_key_and_replay_do_not_open_or_break(self):
        self.up()
        other = secrets.token_bytes(32)
        line, _ = clock_link.ChronySource('synthetic:' + self.edge_ctl, True).sample()
        self.mon.on_edge_health(clock_link.health_message('edge', 'limo-01', 'boot-x', 'forged', 10**6, line, 30_000_000, other),
                                time.monotonic_ns())
        self.mon.on_probe_reply(self.edge.last_reply, time.monotonic_ns(), time.time_ns())     # 이미 쓴 응답 재전송
        self.spin(1.0)
        self.assertTrue(self.gate.ok, self.gate.reason)
        r = self.mon.rejects()
        self.assertIn('EDGE_HEALTH_AUTH_FAILED', r)
        self.assertIn('PROBE_UNKNOWN_OR_REPLAYED', r)
        self.mon._next_probe = 0.0
        self.assertIsNone(clock_link.probe_reply(self.mon.due_probe(), 'limo-01', 'b', 0, other, 0, 0, session_id=self.edge.session))
        self.assertIsNone(self.mon.due_probe())                  # 주기 안에는 새 프로브를 만들지 않는다

    def test_second_signed_reporter_session_latches(self):
        self.up()
        line, _ = clock_link.ChronySource('synthetic:' + self.edge_ctl, True).sample()
        self.mon.on_edge_health(clock_link.health_message('edge', 'limo-01', 'boot-e', 'second-session', 1, line, 0, self.key),
                                time.monotonic_ns())
        self.assertTrue(self.spin(2.0, lambda: not self.gate.ok))
        self.assertEqual(self.gate.reason, 'EDGE_SESSION_CHANGED')


class ProbeSessionContractTest(ChainBase):
    """4C 인계 v3 §3: 프로브 응답의 session_id는 필수이며 HMAC 서명 대상이다(결속 판정은 test_clock_channel·통합 시험)."""

    def test_session_is_signed(self):
        self.start()
        reply = json.loads(clock_link.probe_reply(self.mon.due_probe(), 'limo-01', 'boot-e', 0, self.key, time.monotonic_ns(),
                                                  time.time_ns(), session_id=self.edge.session))
        self.assertEqual(reply['session_id'], self.edge.session)
        self.assertTrue(verify_clock_health_hmac(reply, self.key))
        for changed in ({**reply, 'session_id': '0' * 16}, {k: v for k, v in reply.items() if k != 'session_id'}):
            self.assertFalse(verify_clock_health_hmac(changed, self.key))

    def test_bad_session_format_is_refused(self):
        self.start()
        probe = self.mon.due_probe()
        for bad in (None, '', 'abc', 'A' * 16, '0' * 17, 'g' * 16):
            with self.assertRaises(ValueError):
                clock_link.probe_reply(probe, 'limo-01', 'boot-e', 0, self.key, 1, 1, session_id=bad)
        with self.assertRaises(TypeError):
            clock_link.probe_reply(probe, 'limo-01', 'boot-e', 0, self.key, 1, 1)


class ReceiveTimeTest(ChainBase):
    """4C: 수신부가 찍은 수신 시각이 그대로 감시기까지 가고, 처리 시각으로 갱신되지 않는다(F1·F2)."""

    def health(self, seq):
        line, _ = clock_link.ChronySource('synthetic:' + self.edge_ctl, True).sample()
        return clock_link.health_message('edge', 'limo-01', 'boot-e', self.edge.session, seq, line, 0, self.key)

    def feed_old(self, delay_ns=900_000_000):
        """프로브를 보내고 delay 뒤에 처리한다. 수신 시각은 보낸 직후(수신부가 받은 시각)로 넣는다."""
        self.start()
        self.mon.stop_event.set()                                    # 평가 스레드 없이 감시기를 직접 평가한다
        self.mon._central_sample(clock_link.ChronySource('synthetic:' + self.central_ctl, True).sample()[0], 0)
        probe = self.mon.due_probe()
        message = self.health(1)
        reply = clock_link.probe_reply(probe, 'limo-01', 'boot-e', 0, self.key, time.monotonic_ns(), time.time_ns(),
                                       session_id=self.edge.session)
        rx_mono, rx_wall = time.monotonic_ns(), time.time_ns()        # 수신부가 받은 시각(응답을 보낸 뒤)
        time.sleep(delay_ns / 1e9)
        self.assertTrue(self.mon.on_edge_health(message, rx_mono))
        self.assertTrue(self.mon.on_probe_reply(reply, rx_mono, rx_wall))
        return rx_mono, rx_wall

    def test_receive_time_reaches_monitor_unchanged(self):
        rx_mono, rx_wall = self.feed_old()
        self.assertEqual(self.mon.monitor.edge_sample.rx_mono_ns, rx_mono)
        self.assertEqual(self.mon.monitor.last_probe.t4_c_mono_ns, rx_mono)
        self.assertEqual(self.mon.monitor.last_probe.t4_c_wall_ns, rx_wall)
        self.assertGreaterEqual(self.mon.declared_snapshot(time.monotonic_ns())['age_s'], 0.9)

    def test_processing_delay_does_not_extend_expiry(self):
        rx_mono, _ = self.feed_old()
        self.mon._central_sample(clock_link.ChronySource('synthetic:' + self.central_ctl, True).sample()[0], 0)
        self.assertTrue(self.mon.monitor.evaluate(rx_mono + 1_990_000_000).ok)
        late = self.mon.monitor.evaluate(rx_mono + 2_010_000_000)       # 처리 시각 기준이면 아직 2.0 s 안이다
        self.assertEqual((late.ok, late.reason), (False, 'EDGE_HEALTH_EXPIRED'))

    def test_receive_time_is_required(self):
        self.start()
        with self.assertRaises(TypeError):
            self.mon.on_edge_health(self.health(1))
        for bad in (None, 0, -1, 1.5, True):
            with self.assertRaises(TypeError):
                self.mon.on_edge_health(self.health(1), bad)
            with self.assertRaises(TypeError):
                self.mon.on_probe_reply('{}', bad, 1)


class PathFaultTest(ChainBase):
    """4C: 증거 경로·결속 장애의 래치. 첫 사유 유지, 옛 증거 무효, 자동 회복 없음."""

    def test_path_fault_discards_evidence_and_never_reopens(self):
        self.up()
        self.mon.fail_path('EDGE_EVIDENCE_PATH_FAILED:EOF', True)
        self.gate.latch('EDGE_EVIDENCE_PATH_FAILED:EOF')
        self.assertEqual(self.gate.check(time.monotonic_ns()), (False, 'EDGE_EVIDENCE_PATH_FAILED:EOF'))
        self.assertIsNone(self.mon.monitor.edge_sample)
        self.assertIsNone(self.mon.monitor.last_probe)
        self.assertEqual(self.mon.monitor.pending_probes, {})
        self.assertIsNone(self.mon.declared_snapshot(time.monotonic_ns()))
        st = self.mon.latest()
        self.assertEqual((st['ok'], st['latched_fault'], st['offset_ns'], st['probe_seq']),
                         (False, 'EDGE_EVIDENCE_PATH_FAILED:EOF', None, None))
        self.spin(1.5)                                                   # 정상 증거를 계속 넣어도
        self.assertEqual((self.gate.ok, self.gate.reason), (False, 'EDGE_EVIDENCE_PATH_FAILED:EOF'))
        self.assertIsNone(self.mon.monitor.edge_sample)
        self.assertEqual(self.gate.offsets(), (None, None))

    def test_identity_fault_keeps_estimate_but_closes(self):
        self.up()
        self.mon.stop_event.set()
        time.sleep(0.25)
        before, sample = self.mon.monitor.last_probe, self.mon.monitor.edge_sample
        self.mon.fail_path('EDGE_SESSION_CHANGED', False)
        self.assertIs(self.mon.monitor.last_probe, before)
        self.assertIs(self.mon.monitor.edge_sample, sample)
        self.assertEqual((self.mon.latest()['ok'], self.mon.latest()['reason']), (False, 'EDGE_SESSION_CHANGED'))
        self.mon._next_probe = 0.0
        r = clock_link.probe_reply(self.mon.due_probe(), 'limo-01', 'boot-e', 5_000_000, self.key, time.monotonic_ns(),
                                   time.time_ns(), session_id=self.edge.session)
        self.assertFalse(self.mon.on_probe_reply(r, time.monotonic_ns(), time.time_ns()))
        self.assertIs(self.mon.monitor.last_probe, before)

    def test_first_reason_is_kept(self):
        self.up()
        line, _ = clock_link.ChronySource('synthetic:' + self.edge_ctl, True).sample()
        self.mon.on_edge_health(clock_link.health_message('edge', 'limo-01', 'boot-e', 'f' * 16, 1, line, 0, self.key),
                                time.monotonic_ns())                     # 감시기가 먼저 래치
        self.assertEqual(self.mon.fail_path('EDGE_EVIDENCE_PATH_FAILED:EOF', True), 'EDGE_SESSION_CHANGED')
        self.assertEqual(self.mon.latest()['reason'], 'EDGE_SESSION_CHANGED')
        gate = clock_link.ClockGate()
        gate.latch('A')
        gate.latch('B')
        gate.feed({'central_session_id': 's', 'seq': 1, 'ok': False, 'reason': 'C', 'latched_fault': 'C'}, 1)
        gate.feed({'central_session_id': 't', 'seq': 2, 'ok': True, 'reason': 'OK'}, 2)
        self.assertEqual(gate.check(3), (False, 'A'))


class KeyAndSourceTest(unittest.TestCase):
    def test_key_file_rules(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / 'k'
            p.write_bytes(secrets.token_bytes(32))
            p.chmod(0o644)
            with self.assertRaises(ValueError):
                clock_link.load_key(str(p))
            p.chmod(0o600)
            self.assertEqual(len(clock_link.load_key(str(p))), 32)
            p.write_bytes(b'short')
            with self.assertRaises(ValueError):
                clock_link.load_key(str(p))
            link = Path(d) / 'l'
            link.symlink_to(p)
            with self.assertRaises(ValueError):
                clock_link.load_key(str(link))

    def test_synthetic_needs_explicit_flag(self):
        with self.assertRaises(ValueError):
            clock_link.ChronySource('synthetic:/x')
        with self.assertRaises(ValueError):
            clock_link.ChronySource('ntpq')
        with self.assertRaises(ChronyParseError):
            clock_link.ChronySource('synthetic:/nonexistent', True).sample()


class GateClockTest(unittest.TestCase):
    def test_goal_gate_requires_clock_when_enabled(self):
        import test_d5_unit as u
        from goal_gate_core import GoalGate, Policy, edge_problem
        base = u.state()
        mock = Policy(profile='mock')
        self.assertIsNone(edge_problem(base, mock))
        for clock, want in ((None, 'EDGE_CLOCK_SYNC:MISSING'), ({'ok': False, 'reason': 'SYNC_MONITOR_EXPIRED'},
                            'EDGE_CLOCK_SYNC:SYNC_MONITOR_EXPIRED'), ({'ok': 'true'}, 'EDGE_CLOCK_SYNC:None'), ({'ok': True, 'reason': 'OK'}, None)):
            s = u.state(edge={'clock': clock})
            self.assertEqual(edge_problem(s, mock), want, clock)
        g = GoalGate(mock)
        s = u.state(edge={'clock': {'ok': False, 'reason': 'X'}})
        g.update(s, 1.0)
        out = g.arm_request('op', 'c1', 1.0)
        self.assertIn('EDGE_CLOCK_SYNC:X', str(out) + str(g.update(s, 10.0)))
        self.assertIsNone(g.arm)


class CentralNetModeTest(unittest.TestCase):
    def run_net(self, *extra):
        # D6-HOOK-1: 시험 기능 조합(--assume-synced 등)은 시험 프로파일을 명시해야 한다
        return subprocess.run(['python3', '-s', '-B', str(CAND / 'edge_link/central_net.py'), '--ipc', '/nonexistent/s', '--issuer-id', '1',
                               '--deploy-profile', 'mock', *extra], capture_output=True, text=True, timeout=30)

    def test_refuses_clock_mode_without_ingest_channel(self):
        """4C: 시계 감시 모드에는 수신부 채널이 필수(직접 구독으로 되돌아가지 않음), 다른 모드에는 쓰지 않는다."""
        for extra in (('--clock-hmac-key-file', '/nonexistent'), ('--assume-synced', '--clock-frame-fd', '5')):
            r = self.run_net(*extra)
            self.assertEqual(r.returncode, 78, (extra, r.stderr[-300:]))
            self.assertIn('CLOCK_CHANNEL_REQUIRED', r.stderr)

    def test_refuses_without_ingest_modules(self):
        """모듈이 있는 환경에서도 **그 자식 프로세스 안에서만** import를 막아 누락을 재현한다(파일은 건드리지 않음)."""
        blocker = ('import runpy, sys\n'
                   'sys.modules[sys.argv[1]] = None\n'               # None 항목은 import를 ImportError(name=…)로 만든다
                   'sys.argv = sys.argv[2:]\n'
                   'runpy.run_path(sys.argv[0], run_name="__main__")\n')
        for module in ('clock_binding', 'clock_ingest_wire'):
            r = subprocess.run(['python3', '-s', '-B', '-c', blocker, module, str(CAND / 'edge_link/central_net.py'), '--ipc',
                                '/nonexistent/s', '--issuer-id', '1', '--clock-hmac-key-file', '/nonexistent', '--clock-frame-fd', '5'],
                               capture_output=True, text=True, timeout=30)
            self.assertEqual(r.returncode, 78, (module, r.stderr[-300:]))
            self.assertIn('CLOCK_INGEST_MODULES_MISSING:%s' % module, r.stderr)

    def test_refuses_without_exactly_one_clock_mode(self):
        for extra in ((), ('--assume-synced', '--sim-clock'), ('--assume-synced', '--clock-hmac-key-file', '/nonexistent')):
            r = self.run_net(*extra)
            self.assertEqual(r.returncode, 78, (extra, r.stderr[-300:]))
        r = self.run_net('--clock-offset-ns', '0', '--clock-uncertainty-ns', '0')
        self.assertEqual(r.returncode, 78, r.stderr[-300:])


if __name__ == '__main__':
    unittest.main()
