"""접근 통제 판정의 음성 시험(ROS·DDS 없음, 실제 SROS2 런타임 확인이 **아니다**): 충돌·근거 부족·양성 대조 없음이 통과하지 않는가.

시험 파일은 mkdtemp 아래에 만들고 지우지 않는다. 자식 프로세스 시험은 파이썬 대역만 띄우며 core를 만들지 않는 SIGKILL을 쓴다.
"""
import contextlib
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for p in ('candidate/clock_sync', 'candidate/gate', 'candidate/edge_link', 'tests/vnet', 'analysis', 'tests'):
    sys.path.insert(0, str(ROOT / p))

import acl_supervise                                            # noqa: E402
import acl_verdict as av                                        # noqa: E402
import clock_acl_probe as probe_tool                            # noqa: E402
import test_clock_evidence as tce                               # noqa: E402

EXITED = {'returncode': 0, 'timed_out': False}
DENY = '[SECURITY Error] rt%s topic not found in allow rule. -> Function check_create_datawriter'


def good(role):
    rows = [{'kind': k, 'topic': t, 'expected': e, 'created': e, 'error': None if e else 'RCLError'} for k, t, e in probe_tool.EXPECT[role]]
    probe = {'role': role, 'secure': True, 'completed': True, 'error': None, 'rows': rows,
             'received': {'live_probe': True, 'marker': True} if role == 'edge_clock' else None}
    log = '\n'.join(DENY % t for _, t, e in probe_tool.EXPECT[role] if not e)
    return probe, log


def verdict(role, probe=None, log=None, exit_record=EXITED):
    p, text = good(role)
    return av.role_verdict(role, p if probe is None else probe, text if log is None else log, exit_record)


def write_roles(run, **over):
    for role in av.ROLES:
        probe, log = good(role)
        base = '%s/acl_%s.json' % (run, role)
        Path(base + '.probe.json').write_text(json.dumps(probe))
        Path(base + '.log').write_text(over.get(role + '_log', log))
        Path(base + '.exit.json').write_text(json.dumps(over.get(role + '_exit', EXITED)))


class ClassifyTest(unittest.TestCase):
    def test_exit_kinds(self):
        for args, want in (((0,), 'EXIT_OK'), ((1,), 'EXIT_ERROR:1'), ((78,), 'EXIT_ERROR:78'), ((-11,), 'SIGNAL:11'), ((139,), 'SIGNAL:11'),
                           ((134,), 'SIGNAL:6'), ((-9,), 'SIGNAL:9'), ((124,), 'TIMEOUT'), ((-9, True), 'TIMEOUT'), ((None,), 'UNKNOWN'),
                           (('0',), 'UNKNOWN'), ((False,), 'UNKNOWN')):
            self.assertEqual(av.classify_exit(*args), want, args)

    def test_crash_text(self):
        for line in ('timeout: the monitored command dumped core', 'Fatal Python error: Segmentation fault',
                     'tcache_thread_shutdown(): unaligned tcache chunk detected', 'terminate called after throwing an instance',
                     '[ERROR] [x]: process has died [pid 3, exit code -11, cmd ...]'):
            self.assertTrue(av.crash_lines(line), line)
        for line in ('process has died [pid 3, exit code 1, cmd ...]', DENY % '/edge/clock_health', 'killed by SIGINT request', ''):
            self.assertFalse(av.crash_lines(line), line)


class RoleVerdictTest(unittest.TestCase):
    def test_complete_roles_pass_and_keep_subscription_unverified(self):
        for role in av.ROLES:
            v = verdict(role)
            self.assertTrue(v['pass'], v['problems'])
            self.assertTrue(v['unverified'] and all(u['status'] == 'NOT_VERIFIED' for u in v['unverified']))

    def test_contract_has_no_denied_subscription(self):
        for role in av.ROLES:
            self.assertFalse([r for r in probe_tool.EXPECT[role] if r[0] == 'sub' and not r[2]])

    def failed(self, v, mark):
        self.assertFalse(v['pass'], mark)
        self.assertTrue(any(p.startswith(mark) for p in v['problems']), (mark, v['problems']))

    def test_abnormal_end_is_never_a_refusal_even_with_denial_text(self):
        for role in av.ROLES:
            for rc in (-11, 139, -6, 134, -9):
                self.failed(verdict(role, exit_record={'returncode': rc, 'timed_out': False}), 'CRASH')
            self.failed(verdict(role, log=good(role)[1] + '\nSegmentation fault'), 'CRASH')
            self.failed(verdict(role, exit_record={'returncode': -9, 'timed_out': True}), 'PROBE_NOT_COMPLETED')
            self.failed(verdict(role, exit_record={'returncode': 1, 'timed_out': False}), 'PROBE_NOT_COMPLETED')
        self.failed(av.role_verdict('central_net', None, good('central_net')[1], None), 'PROBE_NOT_COMPLETED')
        self.failed(av.role_verdict('central_net', None, '', EXITED), 'NO_PROBE_RESULT')
        self.failed(av.role_verdict('central_net', good('central_net')[0], None, EXITED), 'NO_PROBE_LOG')

    def test_each_missing_proof_fails(self):
        for role in av.ROLES:
            self.failed(verdict(role, log=''), 'DENIAL_NOT_PROVEN')
            self.failed(verdict(role, log=DENY % '/edge/other'), 'DENIAL_NOT_PROVEN')
            for change, mark in ((('secure', False), 'SECURITY_NOT_ENFORCED'), (('completed', False), 'PROBE_INCOMPLETE'),
                                 (('error', 'RCLError'), 'PROBE_INCOMPLETE'), (('role', 'x'), 'ROLE_MISMATCH'),
                                 (('rows', []), 'ROWS_DO_NOT_MATCH_CONTRACT')):
                probe = {**good(role)[0], change[0]: change[1]}
                self.failed(verdict(role, probe=probe), mark)
            probe = good(role)[0]
            next(r for r in probe['rows'] if not r['expected'])['created'] = True
            self.failed(verdict(role, probe=probe), 'DENIAL_NOT_PROVEN')
            probe = good(role)[0]
            for r in probe['rows']:
                r['created'] = False
            self.failed(verdict(role, probe=probe), 'NO_POSITIVE_CONTROL')
            self.failed(verdict(role, probe=probe), 'ALLOWED_NOT_CREATED')

    def test_edge_receive_is_the_positive_control(self):
        for received in (None, {}, {'live_probe': True, 'marker': False}, {'live_probe': False, 'marker': True},
                         {'live_probe': 'yes', 'marker': True}):
            self.failed(verdict('edge_clock', probe={**good('edge_clock')[0], 'received': received}), 'POSITIVE_CONTROL_NOT_RECEIVED')


class IngestExitTest(unittest.TestCase):
    def test_only_an_error_exit_can_be_a_refusal(self):
        line = 'clock_pair: ingest exited rc=%d, closing central_net after 0.50 s t_wall=1.0000 t_mono=2.0000'
        for rc in (2, 78, 1):
            self.assertIsNone(av.ingest_exit_problem(line % rc))
        for text in (line % -11, line % 139, line % -6, line % 0, line % 124, '', 'clock_pair: ingest exited', (line % 2) + '\n' + (line % 2)):
            self.assertIsNotNone(av.ingest_exit_problem(text), text)


class GateTest(unittest.TestCase):
    """승인 판정기 main()의 실제 판정 순서. 실행 폴더는 만든 것이다."""

    def closed(self):
        t = tce.GateDecisionTest()
        _, exp, run = t.build(label='ingest_as_central')
        (run / 'edge_out.csv').write_text(''.join('%.3f,0,0\n' % (tce.T + i * 0.02) for i in range(1500)))
        (run / 'net.log').write_text('clock_pair: ingest exited rc=2\n')
        (run / 'ingest.log').write_text('[INFO] [rcl]: Found security directory: /tmp/d5sec-x/ks/enclaves/d5/central_net\n'
                                        'rt/edge/clock_health topic not found in allow rule.\n')
        (run / 'net_status.jsonl.events').write_text('')
        pos = run.parent / 'p-acl'
        pos.mkdir()
        (pos / 'result.json').write_text(json.dumps({'checks': [{'name': 'allowed_roles_deliver_evidence', 'status': 'PASS'}]}))
        (pos / 'raw_evidence.json').write_text(json.dumps({'status': 'OK'}))
        (pos / 'env.txt').write_text('run=p-acl scen=clk_acl\n')
        write_roles(pos)
        for folder in (run, pos):
            (folder / 'policy_link.xml').write_text('<policy/>')
            (folder / 'governance_link.xml').write_text('<governance/>')
        return t, exp, run, pos

    def code(self, t, exp, run, kind):
        return t.code(exp, run, kind)

    def test_closed_denied_passes_only_with_all_evidence(self):
        t, exp, run, _ = self.closed()
        self.assertEqual(self.code(t, exp, run, 'closed_denied'), 0)

    def test_closed_denied_crash_is_a_crash(self):
        for name, text in (('net.log', 'clock_pair: ingest exited rc=-11\n'), ('net.log', 'clock_pair: ingest exited rc=139\n'),
                           ('ingest.log', 'rt/edge/clock_health topic not found in allow rule.\nSegmentation fault\n')):
            t, exp, run, _ = self.closed()
            (run / name).write_text(text)
            self.assertEqual(self.code(t, exp, run, 'closed_denied'), 34, text)

    def test_closed_denied_without_positive_control_or_identity_stops(self):
        for change in (lambda r, p: (p / 'result.json').write_text(json.dumps({'checks': []})),
                       lambda r, p: (p / 'raw_evidence.json').write_text(json.dumps({'status': 'FAILED'})),
                       lambda r, p: (p / 'env.txt').write_text('run=p-acl scen=clk_ikill\n'),
                       lambda r, p: (p / 'policy_link.xml').write_text('<other/>'),
                       lambda r, p: (p / 'acl_edge_clock.json.exit.json').write_text(json.dumps({'returncode': -11, 'timed_out': False})),
                       lambda r, p: (p / 'result.json').rename(p / 'moved'),
                       lambda r, p: (r / 'ingest.log').write_text('rt/edge/clock_health topic not found in allow rule.\n'),
                       lambda r, p: (r / 'ingest.log').write_text(
                           'Found security directory: /k/enclaves/d5/central_clock_ingest\nrt/edge/clock_health topic not found in allow rule.\n'),
                       lambda r, p: (r / 'net.log').write_text('clock_pair: ingest exited rc=0\n')):
            t, exp, run, pos = self.closed()
            change(run, pos)
            self.assertEqual(self.code(t, exp, run, 'closed_denied'), 24)

    def check_run(self, **over):
        t = tce.GateDecisionTest()
        _, exp, run = t.build(label='acl')
        (run / 'env.txt').write_text('run=%s scen=clk_acl\n' % run.name)
        write_roles(run, **over)
        return t, exp, run

    def test_acl_check_run_rejudges_raw_files_and_reports_unmet_contract(self):
        t, exp, run = self.check_run()
        out = io.StringIO()
        old_root, old_argv = tce.s4c_gate.base.ROOT, sys.argv
        tce.s4c_gate.base.ROOT, sys.argv = exp, ['s4c_gate.py', str(run), 'baseline/m', 'check']
        try:
            with contextlib.redirect_stdout(out):
                tce.s4c_gate.main()
        finally:
            tce.s4c_gate.base.ROOT, sys.argv = old_root, old_argv
        self.assertIn('subscribe_denial=NOT_VERIFIED contract=UNMET', out.getvalue())
        t, exp, run = self.check_run(central_net_log='')
        self.assertEqual(self.code(t, exp, run, 'check'), 24)
        t, exp, run = self.check_run(edge_clock_exit={'returncode': -11, 'timed_out': False})
        self.assertEqual(self.code(t, exp, run, 'check'), 34)
        t, exp, run = self.check_run()
        (run / 'result.json').write_text(json.dumps({'checks': [{'name': 'acl_edge_clock_passed', 'status': 'FAIL'}]}))
        (run / 'acl_probe.log').write_text('timeout: the monitored command dumped core\n')
        self.assertEqual(self.code(t, exp, run, 'check'), 34)


CHILD = """
import json, os, signal, sys, time
sys.path.insert(0, sys.argv[1])
import clock_acl_probe as p
out, mode = sys.argv[2], sys.argv[3]
role = 'central_net'
rows = [{'kind': k, 'topic': t, 'expected': e, 'created': e} for k, t, e in p.EXPECT[role]]
for k, t, e in p.EXPECT[role]:
    if not e:
        print('rt%s topic not found in allow rule. keystore=/tmp/d5sec-AbC123/ks' % t, flush=True)
if mode == 'crash':
    os.kill(os.getpid(), signal.SIGKILL)
if mode == 'hang':
    time.sleep(30)
open(out + '.probe.json', 'x').write(json.dumps({'role': role, 'secure': True, 'completed': True, 'error': None, 'rows': rows}))
"""


class SupervisorTest(unittest.TestCase):
    def go(self, mode, timeout=20):
        out = str(Path(tempfile.mkdtemp(prefix='t-acl-')) / 'acl_central_net.json')
        cmd = [sys.executable, '-I', '-B', '-c', CHILD, str(ROOT / 'tests/vnet'), out, mode]
        with contextlib.redirect_stdout(io.StringIO()):
            code = acl_supervise.supervise('central_net', out, cmd, timeout)
        return code, out, json.loads(Path(out).read_text()), cmd

    def test_normal_child_passes_and_keystore_path_is_hidden(self):
        code, out, v, cmd = self.go('ok')
        self.assertEqual((code, v['pass'], v['exit']), (0, True, 'EXIT_OK'), v['problems'])
        log = Path(out + '.log').read_text()
        self.assertNotIn('d5sec-AbC123', log)
        self.assertIn('d5sec-***', log)
        with contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(acl_supervise.supervise('central_net', out, cmd), 2)     # 덮어쓰지 않는다

    def test_killed_child_fails_although_denial_text_was_written(self):
        code, out, v, _ = self.go('crash')
        self.assertEqual((code, v['pass'], v['exit']), (1, False, 'SIGNAL:9'))
        self.assertIn('allow rule', Path(out + '.log').read_text())
        self.assertEqual(json.loads(Path(out + '.exit.json').read_text())['returncode'], -9)

    def test_hanging_child_is_stopped_and_fails(self):
        code, _, v, _ = self.go('hang', timeout=2)
        self.assertEqual((code, v['pass'], v['exit']), (1, False, 'TIMEOUT'))


if __name__ == '__main__':
    unittest.main(verbosity=1)
