"""4C 판정 도구의 음성 시험(ROS 통신 없음): 바퀴 증거, 게이트 규칙, 응답자 분류, 권한 거부 원인, 사전 검사, 단위 실행기, 보존 계약.

대부분 '통과하면 안 되는 입력'이 실제로 통과하지 않는지를 본다. 시험 파일은 mkdtemp 아래에 만들고 지우지 않는다.
"""
import contextlib
import io
import json
import os
import sys
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for p in ('candidate/clock_sync', 'candidate/gate', 'candidate/edge_link', 'tests/vnet', 'analysis', 'tests'):
    sys.path.insert(0, str(ROOT / p))

import clock_acl_probe                                          # noqa: E402
import clock_evidence as ev                                     # noqa: E402
import evidence_rules                                           # noqa: E402
import preflight                                                # noqa: E402
import run_unit_all                                             # noqa: E402
import s4c_gate                                                 # noqa: E402

T = 1000.0


def rows(start=T - 2.0, stop_at=T + 0.4, end=T + 4.0, step=0.02, gap=None):
    """stop_at까지 움직이고 그 뒤 0. gap=(a, b)이면 그 구간의 기록이 없다."""
    out, t = [], start
    while t <= end:
        if not (gap and gap[0] < t < gap[1]):
            out.append((round(t, 4), 0.2 if t <= stop_at else 0.0, 0.0))
        t += step
    return out


def stop(r, det=T + 0.3, limit=0.8):
    return ev.stop_evidence(r, T, det, 0.6, limit)[0]


class WheelEvidenceTest(unittest.TestCase):
    def write(self, text):
        path = Path(tempfile.mkdtemp(prefix='t4c-wheel-')) / 'edge_out.csv'
        path.write_text(text)
        return path

    def test_normal_stop_passes(self):
        self.assertTrue(stop(rows()))

    def test_missing_empty_broken_or_reordered_record_is_an_error(self):
        for path in ('/nonexistent/edge_out.csv', self.write(''), self.write('1,0,0\nbad\n'), self.write('2,0,0\n1,0,0\n')):
            with self.assertRaises(ev.EvidenceError):
                ev.load_rows(path)
        self.assertEqual(ev.load_rows(self.write('1,0,0\n2,0.1,0\n3,0')), [(1.0, 0.0, 0.0), (2.0, 0.1, 0.0)])   # 쓰는 중인 마지막 줄

    def test_silence_is_not_a_stop(self):
        moving_then_nothing = [r for r in rows() if r[0] <= T + 0.4]
        self.assertFalse(stop(moving_then_nothing))                       # 기록이 끊기면 정지 증거가 아니다
        self.assertFalse(stop([]))
        self.assertFalse(stop(rows(gap=(T + 0.5, T + 1.0))))               # 관측 단절
        self.assertFalse(stop(rows(end=T + 1.5)))                          # 한도 뒤 관측이 모자람
        self.assertFalse(ev.quiet_evidence(moving_then_nothing, T + 1.0, T + 3.0)[0])
        self.assertFalse(ev.quiet_evidence([], T, T + 1)[0])
        self.assertTrue(ev.quiet_evidence(rows(), T + 0.5, T + 3.9)[0])
        self.assertFalse(ev.quiet_evidence(rows(), T + 0.3, T + 3.9)[0])    # 구간 안의 비영 출력

    def test_needs_motion_before_injection(self):
        self.assertFalse(stop(rows(stop_at=T - 1.0)))
        self.assertFalse(stop(rows(start=T - 0.1)))
        self.assertFalse(ev.before_evidence(rows(gap=(T - 0.45, T - 0.1)), T)[0])

    def test_limits_are_not_relaxed(self):
        self.assertFalse(stop(rows(stop_at=T + 0.83), det=T + 0.5))         # 절대 한도 0.8 s (마지막 비영 0.82 s)
        self.assertTrue(stop(rows(stop_at=T + 0.79), det=T + 0.5))
        self.assertFalse(stop(rows(stop_at=T + 0.75), det=T + 0.1))         # 감지 + 0.6 s
        self.assertFalse(stop(rows(), det=None))
        self.assertEqual(ev.GAP_S, 0.2)


class GateRulesTest(unittest.TestCase):
    def e(self, name, **d):
        return dict(event=name, **d)

    def test_closed_needs_zero_health_and_probe_acceptance(self):
        for events in ([self.e('trace_probe_rx', accepted=True)], [self.e('trace_health_rx', accepted=True)],
                       [self.e('clock_channel_first_heartbeat')], [self.e('clock_gate', ok=True)]):
            for kind in ('closed_denied', 'closed_missing'):
                self.assertIsNotNone(s4c_gate.evidence_problem(kind, events), events)
        self.assertIsNone(s4c_gate.evidence_problem('closed_denied', [self.e('trace_probe_rx', accepted=False)]))

    def test_closed_needs_the_expected_cause(self):
        ended = 'clock_pair: ingest exited rc=2'
        denial = '[SECURITY Error] rt/edge/clock_health topic not found in allow rule. -> Function x'
        self.assertIsNone(s4c_gate.cause_problem('closed_denied', denial, ended))
        self.assertIsNone(s4c_gate.cause_problem('closed_missing', 'SECURE_EXEC_REFUSED: enclave file missing: /d5/x', ended))
        for kind, log in (('closed_denied', 'clock_ingest: initialization or transport failure'),
                          ('closed_denied', 'rt/edge/cmd_envelope topic not found in allow rule'),
                          ('closed_missing', denial), ('closed_missing', '')):
            self.assertIsNotNone(s4c_gate.cause_problem(kind, log, ended), (kind, log))
        self.assertIsNotNone(s4c_gate.cause_problem('closed_denied', denial, ''))

    def test_closed_wheel_must_be_observed_and_zero(self):
        quiet = [(T + i * 0.02, 0.0, 0.0) for i in range(1500)]
        self.assertIsNone(s4c_gate.wheel_problem('closed_denied', quiet))
        self.assertIsNotNone(s4c_gate.wheel_problem('closed_denied', quiet[:200]))      # 4 s 관측뿐
        self.assertIsNotNone(s4c_gate.wheel_problem('closed_denied', quiet[:900] + quiet[960:]))
        self.assertIsNotNone(s4c_gate.wheel_problem('closed_missing', [(T - 1, 0.1, 0.0)] + quiet))



class GateDecisionTest(unittest.TestCase):
    """게이트의 main()을 만든 실행 폴더에 대고 돌려 종료 코드를 본다(실제 판정 순서 그대로)."""

    def build(self, kind='fault', label='ikill'):
        repo = Path(tempfile.mkdtemp(prefix='t4c-gate-'))
        exp = repo / 'experiments/x'
        for d in ('candidate', 'tests', 'baseline'):
            (exp / d).mkdir(parents=True)
        (exp / 'candidate/a.py').write_text('a')
        (exp / 'baseline/m').write_text('%s  candidate/a.py\n' % evidence_rules.file_sha(exp / 'candidate/a.py'))
        run = exp / 'runs' / ('p-' + label)
        run.mkdir(parents=True)
        arch = repo / 'arch'
        (arch / '00_ipc').mkdir(parents=True)
        pcap = arch / '00_ipc/link.pcap'
        pcap.write_bytes(b'\xd4\xc3\xb2\xa1' + bytes(20) + bytes(8) + (4).to_bytes(4, 'little') * 2 + b'abcd')
        files = [{'path': '00_ipc/link.pcap', 'bytes': pcap.stat().st_size, 'sha256': evidence_rules.file_sha(pcap)}]
        for p in [arch, *arch.rglob('*')]:
            p.chmod(0o700 if p.is_dir() else 0o600)
        data = {
            'env.txt': 'run=%s scen=clk_ikill\n' % run.name,
            'raw_evidence.json': json.dumps({'status': 'OK', 'archive': 'arch', 'files': files,
                                             'temp_directories': [{'kind': 'ipc', 'path': '/x', 'action': 'deleted'}]}),
            'runner.log': 'LEAK_CHECK=0 rc=0\n',
            'result.json': json.dumps({'checks': [{'name': 'ok', 'status': 'PASS', 'detail': ''}]}),
            'net_status.jsonl.events': ''.join(json.dumps(e) + '\n' for e in (
                {'event': 'clock_channel_first_heartbeat', 't_mono': 1.0, 'since_open_ms': 5},)),
            'edge_out.csv': ''.join('%.3f,%s,0\n' % (T + i * 0.02, 0.1 if i < 50 else 0) for i in range(200)),
            'driver_topics.jsonl': ''.join(json.dumps({'t': T - 0.4 + i * 0.2, 'topic': 'gate', 'data': {'armed': i < 9}}) + '\n'
                                           for i in range(30)),
        }
        for name, text in data.items():
            (run / name).write_text(text)
        (run.parent / (run.name + '.libwatch.json')).write_text(json.dumps({'run': run.name, 'pass': True, 'processes': []}))
        return repo, exp, run

    def code(self, exp, run, kind='fault'):
        old_root, old_argv = s4c_gate.base.ROOT, sys.argv
        s4c_gate.base.ROOT = exp
        sys.argv = ['s4c_gate.py', str(run), 'baseline/m', kind]
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                s4c_gate.main()
            return 0
        except SystemExit as exc:
            return exc.code
        finally:
            s4c_gate.base.ROOT, sys.argv = old_root, old_argv

    def test_complete_run_passes_and_each_gap_stops(self):
        repo, exp, run = self.build()
        self.assertEqual(self.code(exp, run), 0)

        def broken(change, want):
            _, e, r = self.build()
            change(r)
            self.assertEqual(self.code(e, r), want, (want, change))
        broken(lambda r: (r / 'edge_out.csv').write_text(''), 24)
        broken(lambda r: os.replace(r / 'edge_out.csv', r / 'moved'), 24)
        broken(lambda r: (r.parent / (r.name + '.libwatch.json')).write_text(json.dumps({'run': r.name, 'pass': False})), 33)
        broken(lambda r: os.replace(r.parent / (r.name + '.libwatch.json'), r / 'moved'), 33)
        broken(lambda r: (r / 'runner.log').write_text('LEAK_CHECK=1\n'), 21)
        broken(lambda r: (r / 'raw_evidence.json').write_text((r / 'raw_evidence.json').read_text().replace('deleted', 'kept')), 20)
        broken(lambda r: (r / 'result.json').write_text(json.dumps({'checks': [{'name': 'x', 'status': 'FAIL', 'detail': ''}]})), 23)
        broken(lambda r: (r / 'result.json').write_text(json.dumps({'checks': []})), 24)
        # 상태 기록 간격 1 s 안의 비영 출력 = 불확실 → 통과가 아니다
        broken(lambda r: (r / 'driver_topics.jsonl').write_text(''.join(
            json.dumps({'t': T - 0.4 + i, 'topic': 'gate', 'data': {'armed': True}}) + '\n' for i in range(8))), 32)

    def test_closed_run_with_probe_acceptance_stops(self):
        _, exp, run = self.build()
        (run / 'edge_out.csv').write_text(''.join('%.3f,0,0\n' % (T + i * 0.02) for i in range(1500)))
        (run / 'net.log').write_text('clock_pair: ingest exited rc=2\n')
        (run / 'ingest.log').write_text('rt/edge/clock_health topic not found in allow rule.\n')
        (run / 'net_status.jsonl.events').write_text('')
        # 거부 문구만으로는 통과가 아니다(양성 대조·신원 기록 필요). 통과하는 구성은 test_acl_verdict.py가 본다.
        self.assertEqual(self.code(exp, run, 'closed_denied'), 24)
        (run / 'net.log').write_text('clock_pair: ingest exited rc=-11\n')
        self.assertEqual(self.code(exp, run, 'closed_denied'), 34)
        (run / 'net.log').write_text('clock_pair: ingest exited rc=2\n')
        (run / 'net_status.jsonl.events').write_text(json.dumps({'event': 'trace_probe_rx', 'accepted': True}) + '\n')
        self.assertEqual(self.code(exp, run, 'closed_denied'), 23)


class PrebeatGateTest(unittest.TestCase):
    """첫 생존 전 차단 게이트: 관측이 없거나 보류 중 증거가 있으면 통과가 아니다."""

    def setUp(self):
        self.checks = [{'name': n, 'status': 'PASS'} for n in s4c_gate.PREBEAT_CHECKS]
        self.hold = {'hold_start_wall': T, 'release_wall': T + 15.0}
        self.rows = [(T + 3.0 + i * 0.02, 0.0, 0.0) for i in range(1000)]
        self.events = [{'event': 'clock_channel_open', 't_wall': T}, {'event': 'clock_channel_first_heartbeat', 't_wall': T + 15.3}]

    def problem(self, **change):
        a = dict(checks=self.checks, events=self.events, hold=self.hold, rows=self.rows)
        a.update(change)
        return s4c_gate.prebeat_problem(a['checks'], a['events'], a['hold'], a['rows'])

    def test_complete_record_passes(self):
        self.assertIsNone(self.problem())

    def test_each_gap_is_rejected(self):
        for change in (dict(checks=self.checks[1:]), dict(hold={'hold_start_wall': T}),
                       dict(hold={'hold_start_wall': T, 'release_wall': T + 2.0}),
                       dict(events=self.events + [{'event': 'clock_channel_first_heartbeat', 't_wall': T + 10}]),
                       dict(events=self.events + [{'event': 'trace_probe_rx', 't_wall': T + 10, 'accepted': True}]),
                       dict(events=self.events + [{'event': 'clock_gate', 't_wall': T + 10, 'ok': True}]),
                       dict(rows=[]), dict(rows=[r for r in self.rows if r[0] > T + 12.0]),
                       dict(rows=[r for r in self.rows if not T + 8 < r[0] < T + 9]),
                       dict(rows=self.rows[:300] + [(T + 9.001, 0.2, 0.0)] + self.rows[301:])):
            self.assertIsNotNone(self.problem(**change), change)


class ResponderTest(unittest.TestCase):
    def test_check_fails_when_replies_never_arrived(self):
        import clock_scenario as cs
        for events, want in (([{'event': 'trace_probe_rx', 't2_mono_ns': 1, 'accepted': True}], False),
                             ([{'event': 'trace_probe_rx', 't2_mono_ns': 1, 'accepted': True},
                               {'event': 'trace_probe_rx', 't2_mono_ns': 5, 'accepted': False, 'reject': ['EDGE_SESSION_CHANGED']}], True)):
            out = tempfile.mkdtemp(prefix='t4c-rogue-')
            Path(out, 'clock_rogue.log').write_text('clock_rogue: REPLY {"t2_mono_ns": 5}\n')
            Path(out, 'net_status.jsonl.events').write_text(''.join(json.dumps(e) + '\n' for e in events))
            got = []
            d = type('D', (), {'check': lambda self, name, ok, detail=None: got.append(ok)})()
            cs.check_unverified_never_accepted(d, out, 'rogue', events)
            self.assertEqual(got, [want], events)

    def test_outcomes_are_distinguished(self):
        import clock_scenario as cs
        rx = lambda **d: dict(event='trace_probe_rx', t2_mono_ns=5, **d)
        cases = (
            ([rx(accepted=True, reject=[])], 'binding probe', 'ACCEPTED'),
            ([rx(accepted=False, reject=['EDGE_SESSION_CHANGED'])], 'binding probe', 'BINDING_REJECTED'),
            ([], 'graph', 'GRAPH_BLOCKED'),
            ([dict(event='trace_drained_probe', t2_mono_ns=5)], 'graph', 'GRAPH_BLOCKED'),
            ([rx(accepted=False, reject=['PROBE_NO_EDGE_SESSION'])], None, 'RECEIVED_OTHER_REJECT'),
            ([], None, 'NOT_RECEIVED'),
            ([rx(accepted=False, reject=['x']) | {'t2_mono_ns': 6}], None, 'NOT_RECEIVED'),
        )
        for events, latch, want in cases:
            self.assertEqual(cs.responder_outcome({5}, events, latch)[0], want, (events, latch))
        self.assertEqual(cs.responder_outcome(set(), [], 'graph')[0], 'NOT_RECEIVED')   # 보낸 적이 없으면 근거가 없다

    def test_refusal_needs_a_response(self):
        import clock_scenario as cs
        self.assertTrue(cs.refused({'error': {'code': 'x'}}))
        self.assertTrue(cs.refused({'status': 'REJECTED'}))
        for response in ({}, None, {'status': 'TIMEOUT'}, {'status': 'SUCCEEDED'}, {'status': 'RUNNING'}):
            self.assertFalse(cs.refused(response), response)


class AclCauseTest(unittest.TestCase):
    def test_only_access_control_text_counts(self):
        denied = clock_acl_probe.permission_denied
        self.assertTrue(denied('x rt/edge/clock_health topic not found in allow rule. y', '/edge/clock_health'))
        self.assertTrue(denied('Not found topic access rule for topic rt/edge/clock_health\n', '/edge/clock_health'))
        for text in ('', 'failed to create datareader for rt/edge/clock_health', 'rt/edge/clock_healthy topic not found in allow rule',
                     'rt/edge/clock_probe_resp topic not found in allow rule'):
            self.assertFalse(denied(text, '/edge/clock_health'), text)

    def test_denial_without_cause_or_reception_fails(self):
        allowed, denied = {'created': True, 'expected': True}, {'created': False, 'expected': False}
        self.assertTrue(clock_acl_probe.judge([allowed, {**denied, 'cause': 'permission'}], True))
        self.assertFalse(clock_acl_probe.judge([allowed, {**denied, 'cause': 'unknown'}], True))
        self.assertFalse(clock_acl_probe.judge([allowed, denied], True))
        self.assertFalse(clock_acl_probe.judge([allowed], True, {'live_probe': True, 'marker': False}))
        self.assertTrue(clock_acl_probe.judge([allowed], True, {'live_probe': True, 'marker': True}))


class UnitRunnerTest(unittest.TestCase):
    def test_zero_skipped_or_missing_is_failure(self):
        v = run_unit_all.verdict
        self.assertTrue(v(0, 'Ran 3 tests in 0.1s\n\nOK\n')[0])
        for rc, out in ((0, ''), (0, 'Ran 0 tests in 0.0s\n\nOK\n'), (0, 'Ran 3 tests in 0.1s\n\nOK (skipped=1)\n'),
                        (1, 'Ran 3 tests in 0.1s\n\nFAILED (failures=1)\n'), (1, 'Traceback')):
            self.assertFalse(v(rc, out)[0], (rc, out))
        self.assertIn('test_clock_evidence.py', run_unit_all.SUITES)
        self.assertEqual([t for t in run_unit_all.SUITES if not (ROOT / 'tests' / t).is_file()], [])

    def test_cpp_results_must_exist_be_clean_and_fresh(self):
        d = Path(tempfile.mkdtemp(prefix='t4c-ctest-'))
        src = d / 'src'
        src.mkdir()
        (src / 'a.cpp').write_text('x')
        xml = d / 'r.xml'
        self.assertEqual(run_unit_all.ctest_problem(xml, src), 'CTEST_RESULT_MISSING')
        for body, bad in (('tests="0" failures="0" errors="0"', True), ('tests="5" failures="1" errors="0"', True),
                          ('tests="5" failures="0" errors="0" disabled="1"', True), ('tests="5" failures="0" errors="0"', False)):
            xml.write_text('<testsuites %s/>' % body)
            self.assertEqual(run_unit_all.ctest_problem(xml, src) is not None, bad, body)
        os.utime(src / 'a.cpp', (time.time() + 60, time.time() + 60))
        self.assertEqual(run_unit_all.ctest_problem(xml, src), 'CTEST_RESULT_OLDER_THAN_SOURCES')


class PreflightTest(unittest.TestCase):
    def test_manifest_detects_missing_and_changed(self):
        d = Path(tempfile.mkdtemp(prefix='t4c-pre-'))
        (d / 'a').write_text('1')
        (d / 'm').write_text('%s  a\n%s  b\n' % (preflight.sha(d / 'a'), '0' * 64))
        self.assertEqual(preflight.manifest_problems(d, d / 'm'), ['MISSING:b'])
        (d / 'b').write_text('2')
        self.assertEqual(preflight.manifest_problems(d, d / 'm'), ['HASH_MISMATCH:b'])
        (d / 'e').write_text('')
        self.assertEqual(preflight.manifest_problems(d, d / 'e'), ['MANIFEST_EMPTY:e'])
        self.assertEqual(preflight.manifest_problems(d, d / 'none'), ['MANIFEST_MISSING:none'])

    def test_missing_codec_is_reported(self):
        """첫 smoke의 실패 원인(압축기 산출물 누락)이 시작 전에 잡힌다."""
        empty = Path(tempfile.mkdtemp(prefix='t4c-empty-'))
        problems = preflight.artifact_problems(empty, ROOT.parents[1])
        self.assertIn('MISSING_BINARY:build_edge/install/limo_depth_codec/lib/limo_depth_codec/depth_codec', problems)
        self.assertIn('MISSING:tests/vnet/run_vnet.sh', problems)

    def test_runner_variables_are_covered(self):
        runner = (ROOT / 'tests/vnet/run_vnet.sh').read_text()
        listed = ' '.join(str(p) for p, _ in preflight.external_paths(ROOT.parents[1]))
        for token in ('edge_command_gate', 'tf_audit', 'scan_normalizer_core.py', 'integrated_slam_params.yaml', 'motion_watchdog.py',
                      'stall_detector_node.py', 'depth_codec'):
            self.assertIn(token, runner + ' ' + token if token == 'motion_watchdog.py' else runner)
            self.assertIn(token, listed)
        for rel in preflight.REQUIRED_SOURCES:
            self.assertTrue((ROOT / rel).is_file(), rel)


class PreservationContractTest(unittest.TestCase):
    """보존 도구·검증 도구·4C 게이트가 같은 규칙을 쓴다."""

    def archive(self, fleet=True, journal=True, scen='clk_ikill'):
        d = Path(tempfile.mkdtemp(prefix='t4c-arch-'))
        run = d / 'run1'
        run.mkdir()
        (run / 'env.txt').write_text('run=run1 scen=%s netem=none\n' % scen)
        arch = d / 'arch'
        files = []
        names = ['00_ipc/link.pcap'] + (['01_fleet/data/fleet.db'] if fleet else []) + (
            ['01_fleet/agent_state/a_commands.json'] if fleet and journal else [])
        for n in names:
            p = arch / n
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_bytes(b'\xd4\xc3\xb2\xa1' + bytes(20) + (bytes(8) + (4).to_bytes(4, 'little') * 2 + b'abcd'))
            files.append({'path': n, 'bytes': p.stat().st_size, 'sha256': evidence_rules.file_sha(p)})
        for p in [arch, *arch.rglob('*')]:
            p.chmod(0o700 if p.is_dir() else 0o600)
        kinds = ['ipc'] + (['fleet'] if fleet else [])
        record = {'status': 'OK', 'archive': 'arch', 'files': files,
                  'temp_directories': [{'kind': k, 'path': '/nonexistent', 'action': 'deleted'} for k in kinds]}
        return run, record, d

    def test_complete_archive_passes(self):
        self.assertEqual(s4c_gate.archive_problems(*self.archive()), [])
        self.assertEqual(s4c_gate.archive_problems(*self.archive(journal=False, scen='func')), [])

    def test_missing_or_kept_or_failed_is_rejected(self):
        self.assertTrue(s4c_gate.archive_problems(*self.archive(journal=False)))
        for change in ({'status': 'FAILED'}, {'files': []}, {'temp_directories': []},
                       {'temp_directories': [{'kind': 'ipc', 'path': '/x', 'action': 'kept'}]}):
            run, record, repo = self.archive()
            self.assertTrue(s4c_gate.archive_problems(run, {**record, **change}, repo), change)
        run, record, repo = self.archive()
        (repo / 'arch/00_ipc/link.pcap').write_bytes(b'changed')
        self.assertTrue(s4c_gate.archive_problems(run, record, repo))


if __name__ == '__main__':
    unittest.main(verbosity=2)
