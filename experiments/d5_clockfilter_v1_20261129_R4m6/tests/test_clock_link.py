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


class Edge:
    """edge_clock_reporter가 하는 일을 같은 프로세스에서 흉내 낸다(ROS 없이)."""

    def __init__(self, monitor, key, control):
        self.m, self.key, self.src = monitor, key, clock_link.ChronySource('synthetic:' + control, True)
        self.session, self.seq, self.next_health, self.bias = secrets.token_hex(4), 0, 0.0, 0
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
                self.m.on_edge_health(clock_link.health_message('edge', 'limo-01', 'boot-e', self.session, self.seq, line, self.bias, self.key))
        if probe:
            r = clock_link.probe_reply(probe, 'limo-01', 'boot-e', self.bias, self.key, time.monotonic_ns(), time.time_ns())
            if r:
                self.last_reply = r
                self.m.on_probe_reply(r)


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
        self.mon.on_edge_health(clock_link.health_message('edge', 'limo-01', 'boot-x', 'forged', 10**6, line, 30_000_000, other))
        self.mon.on_probe_reply(self.edge.last_reply)             # 이미 쓴 응답 재전송
        self.spin(1.0)
        self.assertTrue(self.gate.ok, self.gate.reason)
        r = self.mon.rejects()
        self.assertIn('EDGE_HEALTH_AUTH_FAILED', r)
        self.assertIn('PROBE_UNKNOWN_OR_REPLAYED', r)
        self.mon._next_probe = 0.0
        self.assertIsNone(clock_link.probe_reply(self.mon.due_probe(), 'limo-01', 'b', 0, other, 0, 0))
        self.assertIsNone(self.mon.due_probe())                  # 주기 안에는 새 프로브를 만들지 않는다

    def test_second_signed_reporter_session_latches(self):
        self.up()
        line, _ = clock_link.ChronySource('synthetic:' + self.edge_ctl, True).sample()
        self.mon.on_edge_health(clock_link.health_message('edge', 'limo-01', 'boot-e', 'second-session', 1, line, 0, self.key))
        self.assertTrue(self.spin(2.0, lambda: not self.gate.ok))
        self.assertEqual(self.gate.reason, 'EDGE_SESSION_CHANGED')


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
        self.assertIsNone(edge_problem(base, Policy()))
        for clock, want in ((None, 'EDGE_CLOCK_SYNC:MISSING'), ({'ok': False, 'reason': 'SYNC_MONITOR_EXPIRED'},
                            'EDGE_CLOCK_SYNC:SYNC_MONITOR_EXPIRED'), ({'ok': 'true'}, 'EDGE_CLOCK_SYNC:None'), ({'ok': True, 'reason': 'OK'}, None)):
            s = u.state(edge={'clock_required': True, 'clock': clock})
            self.assertEqual(edge_problem(s, Policy()), want, clock)
        g = GoalGate()
        s = u.state(edge={'clock_required': True, 'clock': {'ok': False, 'reason': 'X'}})
        g.update(s, 1.0)
        out = g.arm_request('op', 'c1', 1.0)
        self.assertIn('EDGE_CLOCK_SYNC:X', str(out) + str(g.update(s, 10.0)))
        self.assertIsNone(g.arm)


class CentralNetModeTest(unittest.TestCase):
    def run_net(self, *extra):
        return subprocess.run(['python3', '-s', '-B', str(CAND / 'edge_link/central_net.py'), '--ipc', '/nonexistent/s', '--issuer-id', '1',
                               *extra], capture_output=True, text=True, timeout=30)

    def test_refuses_without_exactly_one_clock_mode(self):
        for extra in ((), ('--assume-synced', '--sim-clock'), ('--assume-synced', '--clock-hmac-key-file', '/nonexistent')):
            r = self.run_net(*extra)
            self.assertEqual(r.returncode, 78, (extra, r.stderr[-300:]))
        r = self.run_net('--clock-offset-ns', '0', '--clock-uncertainty-ns', '0')
        self.assertEqual(r.returncode, 78, r.stderr[-300:])


if __name__ == '__main__':
    unittest.main()
