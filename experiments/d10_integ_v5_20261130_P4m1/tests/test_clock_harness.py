"""4C 런타임 묶음의 시험 도구 확인(ROS 통신 없음): 프레임 주입기, 통로 감사, 판정 규칙, 시나리오 표.

주입기는 실제 해석기·결속(Codex 모듈)에 넣어 종류별 기대 사유가 나오는지 본다. 감사 도구는 실행기와 대역 자식 두 개에 대고 돌린다.
수신부 실행 파일은 **통신 전에 거부하는 인자**로만 실행한다(노드를 만들지 않으므로 DDS 참가자가 없다). 시험 파일은 지우지 않는다.
"""
import json
import os
import signal
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for p in ('candidate/clock_sync', 'candidate/gate', 'candidate/edge_link', 'tests/vnet', 'analysis', 'tests'):
    sys.path.insert(0, str(ROOT / p))

import clock_acl_probe                                          # noqa: E402
import clock_binding                                            # noqa: E402
import clock_fd_audit                                           # noqa: E402
import clock_frame_relay as relay                               # noqa: E402
import clock_ingest_wire as wire                                # noqa: E402
import s4c_gate                                                 # noqa: E402
from clock_frames import heartbeat_payload, pack                # noqa: E402
import test_spawn_clock_pair as pairtest                        # noqa: E402

GID = bytes(range(1, 17)) + bytes(8)
PATH = 'EDGE_EVIDENCE_PATH_FAILED:'
BINARY = ROOT / 'build_ingest/install/clock_ingest/lib/clock_ingest/clock_ingest_node'


class RelayTest(unittest.TestCase):
    def heartbeat(self, seq):
        now = time.monotonic_ns()
        return pack(3, seq, now, heartbeat_payload(now, [GID.hex()], []))

    def run_kind(self, kind):
        """생존 2개 → 주입 → 생존·자료를 흘려 실제 해석기·결속이 내는 첫 사유를 돌려준다."""
        up_w, up_r = socket.socketpair()
        down_w, down_r = socket.socketpair()
        armed, records = [], []
        up_w.sendall(self.heartbeat(1))
        for seq in (2, 3):
            up_w.sendall(self.heartbeat(seq) if seq == 3 else pack(1, seq, time.monotonic_ns(), b'{}', GID))
        up_w.close()
        calls = iter([None] + [kind] * 10)
        relay.relay(up_r, down_w, lambda: next(calls), records.append)
        down_w.close()
        data = b''
        while chunk := down_r.recv(65536):
            data += chunk
        for s in (up_r, down_r):
            s.close()
        decoder, binding = wire.FrameDecoder(), clock_binding.ClockBinding(b'k' * 32, 'limo-01')
        reason = None
        for i in range(len(data)):
            try:
                frames = decoder.feed(data[i:i + 1])
            except wire.FrameError:
                reason = binding.on_stream_end('FRAME_INVALID')
                break
            for f in frames:
                reason = binding.check_stream(f, time.monotonic_ns())
                if reason is None and f.type == wire.HEARTBEAT:
                    dropped, graph = wire.decode_heartbeat(f)
                    reason = PATH + 'INGEST_ERROR' if dropped else binding.update_graph(graph, time.monotonic_ns())
                if reason:
                    break
            if reason:
                break
        if reason is None:
            reason = binding.on_stream_end()
        return reason, records

    def test_each_violation_produces_the_expected_reason(self):
        import clock_scenario
        for kind, want in clock_scenario.FRAME_FAULTS.items():
            reason, records = self.run_kind(kind)
            self.assertEqual(reason, PATH + want, kind)
            self.assertEqual([r['kind'] for r in records], [kind], kind)
            self.assertGreater(records[0]['t_write_mono_ns'], 0)

    def test_delay_holds_frames_in_order_without_changing_them(self):
        for kind, delay in relay.DELAYS_S.items():
            up_w, up_r = socket.socketpair()
            down_w, down_r = socket.socketpair()
            data = [self.heartbeat(i) for i in (1, 2, 3)]
            up_w.sendall(b''.join(data))
            up_w.close()
            records, began = [], time.monotonic()
            self.assertEqual(relay.relay(up_r, down_w, lambda: kind, records.append), 'eof')
            took = time.monotonic() - began
            down_w.close()
            got = b''
            while chunk := down_r.recv(65536):
                got += chunk
            self.assertEqual(got, b''.join(data), kind)
            self.assertEqual([r['kind'] for r in records], [kind])
            self.assertTrue(delay <= took < delay + 0.4, (kind, took))
            for s in (up_r, down_r):
                s.close()

    def test_hold_waits_for_release_and_records_times(self):
        d = tempfile.mkdtemp(prefix='t4c-hold-')
        release = os.path.join(d, 'ingest_release')
        saved, ticks = [], []

        def sleep(s):
            ticks.append(s)
            if len(ticks) == 3:
                open(release, 'w').close()
        info = relay.hold_until(release, lambda x: saved.append(dict(x)), sleep=sleep)
        self.assertEqual(len(ticks), 3)
        self.assertNotIn('release_wall', saved[0])
        self.assertGreaterEqual(info['release_mono'], info['hold_start_mono'])

    def test_no_injection_passes_bytes_unchanged(self):
        up_w, up_r = socket.socketpair()
        down_w, down_r = socket.socketpair()
        data = self.heartbeat(1) + pack(1, 2, 5, b'{"a":1}', GID)
        for i in range(0, len(data), 7):
            up_w.sendall(data[i:i + 7])
        up_w.close()
        self.assertEqual(relay.relay(up_r, down_w, lambda: None, self.fail), 'eof')
        down_w.close()
        got = b''
        while chunk := down_r.recv(65536):
            got += chunk
        self.assertEqual(got, data)
        for s in (up_r, down_r):
            s.close()

    def test_scenario_kinds_match_injector(self):
        import clock_scenario
        self.assertEqual(set(clock_scenario.FRAME_FAULTS), set(relay.KINDS))
        for name, limit in clock_scenario.WHEEL_LIMIT_S.items():
            self.assertLessEqual(limit, clock_scenario.FAULTS[name][2] + clock_scenario.STOP_AFTER_DETECT_S, name)
        self.assertEqual((clock_scenario.WHEEL_LIMIT_S['ikill'], clock_scenario.WHEEL_LIMIT_S['istop']), (0.8, 2.2))
        self.assertEqual((clock_scenario.FAULTS['ikill'][2], clock_scenario.FAULTS['istop'][2]), (0.6, 1.6))


class AuditTest(pairtest.PairTest):
    """실행기 대역 시험의 틀을 빌려 감사 도구를 실제 /proc에 대고 돌린다."""

    def test_audit_passes_for_the_launcher_pair(self):
        p = self.start()
        ingest, net = self.children()
        self.wait_for('net_rx')
        r = clock_fd_audit.audit(net['pid'], ingest['pid'])
        mine = {r['holders']['net'] == [net['pid']], r['holders']['ingest'] == [ingest['pid']]}
        self.assertEqual(mine, {True}, r)
        self.assertEqual((r['nameless'], r['cloexec']['net'], r['opened_via_proc']),
                         ({'net': True, 'ingest': True}, True, {'net': False, 'ingest': False}), r)
        p.send_signal(signal.SIGINT)
        p.wait(10)

    def test_audit_compares_before_and_after_restart(self):
        seen = []
        for n in range(2):
            for name in ('ingest.json', 'net.json', 'net_rx'):
                if (self.dir / name).exists():
                    os.replace(self.dir / name, self.dir / ('%s.%d' % (name, n)))
            p = self.start()
            ingest, net = self.children()
            self.wait_for('net_rx')
            seen.append(clock_fd_audit.audit(net['pid'], ingest['pid'], previous=seen[-1] if seen else None))
            self.assertEqual(seen[-1]['time_ns']['net'], seen[-1]['time_ns']['ingest'])
            self.assertIsNotNone(seen[-1]['time_ns']['net'])
            p.send_signal(signal.SIGINT)
            p.wait(10)
        self.assertEqual(seen[1]['restart'], {'pids': True, 'inodes': True, 'old_holders': [], 'previous_passed': seen[0]['pass']})

    def test_audit_of_the_same_pair_is_not_a_restart(self):
        p = self.start()
        ingest, net = self.children()
        self.wait_for('net_rx')
        first = clock_fd_audit.audit(net['pid'], ingest['pid'])
        again = clock_fd_audit.audit(net['pid'], ingest['pid'], previous=first)
        self.assertFalse(again['pass'])
        self.assertEqual((again['restart']['pids'], again['restart']['inodes']), (False, False))
        self.assertEqual(again['restart']['old_holders'], sorted([net['pid'], ingest['pid']]))
        p.send_signal(signal.SIGINT)
        p.wait(10)

    def test_audit_detects_an_extra_holder(self):
        a, b = socket.socketpair()
        code = 'import sys,time; print(1,flush=True); time.sleep(30)'
        procs = [subprocess.Popen(['python3', '-I', '-c', code, '--fd=%d' % a.fileno()], pass_fds=(a.fileno(),),
                                  stdout=subprocess.PIPE),
                 subprocess.Popen(['python3', '-I', '-c', code, '--clock-frame-fd', str(b.fileno())], pass_fds=(b.fileno(),),
                                  stdout=subprocess.PIPE)]
        try:
            for p in procs:
                p.stdout.readline()
            r = clock_fd_audit.audit(procs[1].pid, procs[0].pid)       # 이 시험 프로세스도 양 끝을 갖고 있다(제외 대상 지정 안 함)
            r2 = clock_fd_audit.audit(procs[1].pid, procs[0].pid, self_pid=0)
            self.assertFalse(r2['pass'])
            self.assertIn(os.getpid(), r2['holders']['net'])
            self.assertNotIn(os.getpid(), r['holders']['net'])
            self.assertFalse(r2['cloexec']['net'])                       # pass_fds로 넘기고 close-on-exec를 켜지 않은 대역
        finally:
            for p in procs:
                p.kill()
                p.wait(5)
                p.stdout.close()
            a.close()
            b.close()


# 상속한 실행기 대역 시험은 test_spawn_clock_pair에서 이미 돈다. 여기서는 감사 시험만 남긴다.
for _name in [n for n in dir(pairtest.PairTest) if n.startswith('test_')]:
    setattr(AuditTest, _name, None)


class JudgeTest(unittest.TestCase):
    def test_gate_evidence_rules(self):
        ev = lambda name, **d: dict(event=name, **d)
        beat = ev('clock_channel_first_heartbeat')
        good = [beat, ev('trace_health_rx', accepted=True), ev('trace_probe_rx', accepted=True), ev('clock_gate', ok=True)]
        self.assertIsNone(s4c_gate.evidence_problem('normal', good))
        self.assertIsNotNone(s4c_gate.evidence_problem('normal', good + [ev('clock_channel_fault', reason='x')]))
        for i in range(len(good)):
            self.assertIsNotNone(s4c_gate.evidence_problem('normal', good[:i] + good[i + 1:]), i)
        self.assertIsNone(s4c_gate.evidence_problem('closed', [ev('clock_gate', ok=False)]))
        self.assertIsNotNone(s4c_gate.evidence_problem('closed', [ev('trace_health_rx', accepted=True)]))
        self.assertIsNotNone(s4c_gate.evidence_problem('closed', [ev('clock_gate', ok=True)]))
        self.assertIsNotNone(s4c_gate.evidence_problem('fault', []))

    def test_startup_time_from_launcher_record(self):
        log = 'clock_pair: started net=5 ingest=6 t_wall=1.0000 t_mono=100.5000\n'
        self.assertEqual(s4c_gate.since_launch_ms(log, {'t_mono': 101.0}), 500.0)
        self.assertIsNone(s4c_gate.since_launch_ms('', {'t_mono': 101.0}))
        self.assertIsNone(s4c_gate.since_launch_ms(log, {}))

    def test_acl_judgement_needs_security(self):
        rows = [{'created': False, 'expected': False, 'cause': 'permission'}, {'created': True, 'expected': True}]
        self.assertTrue(clock_acl_probe.judge(rows, True))
        self.assertFalse(clock_acl_probe.judge(rows, False))
        self.assertFalse(clock_acl_probe.judge([], True))
        self.assertFalse(clock_acl_probe.judge([{'created': True, 'expected': False}], True))


@unittest.skipUnless(BINARY.exists(), '미실행: 수신부 실행 파일 없음')
class IngestRefusalTest(unittest.TestCase):
    """진짜 수신부가 통신을 시작하기 전에 거부하는 입력. 네트워크가 없는 이름공간에서 실행한다."""

    def run_binary(self, *args, fds=()):
        env = {**os.environ, 'ROS_LOG_DIR': tempfile.mkdtemp(prefix='t4c-roslog-')}    # 홈의 로그 폴더에 쓰지 않는다
        return subprocess.run(['unshare', '-rn', str(BINARY), *args], pass_fds=fds, capture_output=True, text=True, timeout=20, env=env)

    def test_refuses_bad_arguments_and_descriptors(self):
        a, b = socket.socketpair()
        server = socket.socket(socket.AF_UNIX)
        server.bind('\0t4c-refuse-%d' % os.getpid())
        server.listen(1)
        named = socket.socket(socket.AF_UNIX)
        named.connect(server.getsockname())
        dgram_a, dgram_b = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        r, w = os.pipe()
        try:
            cases = ((['--frame-fd', str(a.fileno()), '--clock-qos', 'reliable'], (a.fileno(),)),     # 이전 형식
                     (['--fd=%d' % a.fileno()], (a.fileno(),)),
                     (['--fd=%d' % a.fileno(), '--clock-qos=fast'], (a.fileno(),)),
                     (['--fd=2', '--clock-qos=reliable'], ()),
                     (['--fd=999', '--clock-qos=reliable'], ()),
                     (['--fd=%d' % named.fileno(), '--clock-qos=reliable'], (named.fileno(),)),
                     (['--fd=%d' % dgram_a.fileno(), '--clock-qos=reliable'], (dgram_a.fileno(),)),
                     (['--fd=%d' % r, '--clock-qos=reliable'], (r,)))
            for args, fds in cases:
                p = self.run_binary(*args, fds=fds)
                self.assertEqual(p.returncode, 2, (args, p.stderr[-200:]))
                self.assertIn('initialization or transport failure', p.stderr, args)
        finally:
            for s in (a, b, server, named, dgram_a, dgram_b):
                s.close()
            os.close(r)
            os.close(w)


if __name__ == '__main__':
    unittest.main(verbosity=2)
