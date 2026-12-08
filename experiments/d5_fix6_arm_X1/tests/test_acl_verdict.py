"""접근 통제 판정의 단위 시험(ROS·DDS 실행 없음, 실제 SROS2 런타임 확인이 **아니다**): 충돌·예외·근거 부족·양성 대조 없음이 통과하지
않는가. 확인 도구는 대역 rclpy로, 시나리오는 대역 드라이버로 돌린다.

시험 파일은 mkdtemp 아래에 만들고 지우지 않는다. 자식 프로세스 시험은 파이썬 대역만 띄우며 core를 만들지 않는 SIGKILL을 쓴다.
"""
import contextlib
import io
import json
import os
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
for p in ('candidate/clock_sync', 'candidate/gate', 'candidate/edge_link', 'tests/vnet', 'analysis', 'tests'):
    sys.path.insert(0, str(ROOT / p))

import acl_supervise                                            # noqa: E402
import acl_verdict as av                                        # noqa: E402
import clock_acl_probe as probe_tool                            # noqa: E402
import clock_scenario                                           # noqa: E402
import evidence_rules                                           # noqa: E402
import test_clock_evidence as tce                               # noqa: E402

ATT = 'p-acl:0123456789abcdef'
EXITED = {'returncode': 0, 'timed_out': False, 'output_drained': True, 'attempt': ATT}
STARTED = 1000.0
DENY = '[SECURITY Error] rt%s topic not found in allow rule. -> Function check_create_datawriter'
IDENTITY = '[INFO] [1.0] [rcl]: Found security directory: /tmp/d5sec-x/ks/enclaves/d5/%s\n'
CLOCK_DENIAL = 'rt/edge/clock_health topic not found in allow rule.\n'


def good(role, attempt=ATT):
    rows = [{'kind': k, 'topic': t, 'expected': e, 'created': e, 'error': None if e else 'RCLError'} for k, t, e in probe_tool.EXPECT[role]]
    probe = {'role': role, 'secure': True, 'completed': True, 'error': None, 'rows': rows, 'attempt': attempt,
             'marker_sent': 3 if role == 'central_net' else 0,
             'received': {'live_probe': True, 'marker': True} if role == 'edge_clock' else None}
    log = '\n'.join(DENY % t for _, t, e in probe_tool.EXPECT[role] if not e)
    return probe, log


def verdict(role, probe=None, log=None, exit_record=EXITED):
    p, text = good(role)
    return av.role_verdict(role, p if probe is None else probe, text if log is None else log, exit_record)


def write_roles(run, events=True, **over):
    run = Path(run)
    for role in av.ROLES:
        attempt = over.get(role + '_attempt', '%s:0123456789abcdef' % run.name)
        probe, log = good(role, attempt)
        base = '%s/acl_%s.json' % (run, role)
        Path(base + '.probe.json').write_text(json.dumps(probe))
        Path(base + '.log').write_text(av.HEADER % (attempt, role) + '\n' + over.get(role + '_log', log))
        record = {**EXITED, 'attempt': attempt, 'started': STARTED, 'log_sha256': evidence_rules.file_sha(Path(base + '.log')),
                  'probe_sha256': evidence_rules.file_sha(Path(base + '.probe.json')), **over.get(role + '_exit', {})}
        Path(base + '.exit.json').write_text(json.dumps(record))
    if events:
        with open(run / 'net_status.jsonl.events', 'a') as f:
            for name in ('trace_health_rx', 'trace_probe_rx'):
                f.write(json.dumps({'event': name, 'accepted': True, 't_wall': STARTED - 2.0}) + '\n')


def acl_result(run, drop=None, status='PASS', repeat=None):
    checks = [{'name': n, 'status': status, 'detail': ''} for n in av.ACL_CHECKS if n != drop]
    if repeat:
        checks.append({'name': repeat, 'status': 'PASS', 'detail': ''})
    (Path(run) / 'result.json').write_text(json.dumps({'checks': checks}))


def hide(path):
    """필수 증거 하나를 '없는' 상태로 만든다(지우지 않고 이름만 바꾼다)."""
    path.rename(path.with_name(path.name + '.moved'))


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

    def test_contract_has_no_denied_subscription_and_lists_each_as_unverified(self):
        for role in av.ROLES:
            self.assertFalse([r for r in probe_tool.EXPECT[role] if r[0] == 'sub' and not r[2]])
        self.assertEqual({(r, u['topic']) for r in av.ROLES for u in verdict(r)['unverified']},
                         {('central_net', '/edge/clock_health'), ('central_net', '/edge/clock_probe_resp'),
                          ('edge_clock', '/edge/clock_health')})

    def failed(self, v, mark):
        self.assertFalse(v['pass'], mark)
        self.assertTrue(any(p.startswith(mark) for p in v['problems']), (mark, v['problems']))

    def test_abnormal_end_is_never_a_refusal_even_with_denial_text(self):
        for role in av.ROLES:
            for rc in (-11, 139, -6, 134, -9):
                self.failed(verdict(role, exit_record={**EXITED, 'returncode': rc}), 'CRASH')
            self.failed(verdict(role, log=good(role)[1] + '\nSegmentation fault'), 'CRASH')
            self.failed(verdict(role, exit_record={**EXITED, 'returncode': -9, 'timed_out': True}), 'PROBE_NOT_COMPLETED')
            self.failed(verdict(role, exit_record={**EXITED, 'returncode': 1}), 'PROBE_NOT_COMPLETED')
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

    def test_undrained_output_and_attempt_identity(self):
        for role in av.ROLES:
            for drained in (False, None, 'true', 1):
                self.failed(verdict(role, exit_record={**EXITED, 'output_drained': drained}), 'OUTPUT_NOT_DRAINED')
            self.failed(verdict(role, exit_record={k: v for k, v in EXITED.items() if k != 'output_drained'}), 'OUTPUT_NOT_DRAINED')
            for attempt in (None, '', 'p-acl', 'p-acl:XYZ', 'p-acl:0123', 'a b:0123456789abcdef'):
                self.failed(verdict(role, probe={**good(role)[0], 'attempt': attempt}, exit_record={**EXITED, 'attempt': attempt}),
                            'NO_ATTEMPT_ID')
            self.failed(verdict(role, probe=good(role, 'p-acl:ffffffffffffffff')[0]), 'ATTEMPT_MISMATCH')
        for sent in (0, None, -1, True, '3'):
            self.failed(verdict('central_net', probe={**good('central_net')[0], 'marker_sent': sent}), 'POSITIVE_CONTROL_NOT_SENT')

    def test_edge_receive_is_the_positive_control(self):
        for received in (None, {}, {'live_probe': True, 'marker': False}, {'live_probe': False, 'marker': True},
                         {'live_probe': 'yes', 'marker': True}):
            self.failed(verdict('edge_clock', probe={**good('edge_clock')[0], 'received': received}), 'POSITIVE_CONTROL_NOT_RECEIVED')


def fake_rclpy(role, mode, calls):
    """대역 rclpy. mode: ok(거부 문구와 예외) generic(문구 없는 예외) init(초기화 실패) allowed_fail denied_created silent(수신 없음)
    foreign(다른 시도의 표식만 수신)."""
    expected = {(k, t): e for k, t, e in probe_tool.EXPECT[role]}
    callbacks = []

    class Publisher:
        def publish(self, message):
            calls.append(('publish', message.data[:13]))

    class Node:
        def _make(self, kind, topic):
            calls.append((kind, topic))
            allowed = expected.get((kind, topic))
            if allowed is None:
                raise AssertionError('probe touched a topic outside its contract: %s %s' % (kind, topic))
            if allowed and mode == 'allowed_fail':
                raise RuntimeError('generic failure')
            if not allowed and mode != 'denied_created':
                if mode != 'generic':
                    print(DENY % topic)
                raise RuntimeError('failed to create')
            return Publisher()

        def create_publisher(self, kind, topic, depth):
            return self._make('pub', topic)

        def create_subscription(self, kind, topic, callback, depth):
            self._make('sub', topic)
            callbacks.append(callback)

        def destroy_node(self):
            pass

    def init():
        if mode == 'init':
            print('context initialization failed')
            raise RuntimeError('init')

    def spin_once(node, timeout_sec=0.0):
        if mode != 'silent':
            for callback in callbacks:
                attempt = 'old-acl:ffffffffffffffff' if mode == 'foreign' else os.environ.get('D5_ACL_ATTEMPT', '')
                callback(types.SimpleNamespace(data=probe_tool.MARKER))                    # 시도 식별자 없는 표식은 세지 않는다
                callback(types.SimpleNamespace(data='%s:%s' % (probe_tool.MARKER, attempt)))
                callback(types.SimpleNamespace(data='{"probe_nonce": "n"}'))

    class String:
        def __init__(self, data=''):
            self.data = data

    rclpy = types.ModuleType('rclpy')
    rclpy.init, rclpy.shutdown, rclpy.spin_once, rclpy.create_node = init, (lambda: None), spin_once, (lambda name: Node())
    msg = types.ModuleType('std_msgs.msg')
    msg.String = String
    package = types.ModuleType('std_msgs')
    package.msg = msg
    return {'rclpy': rclpy, 'std_msgs': package, 'std_msgs.msg': msg}


class ProbeToolTest(unittest.TestCase):
    """실제 확인 도구의 main()을 대역 rclpy로 돌리고, 남긴 파일을 바깥 판정에 넣는다."""

    def run_probe(self, role, mode):
        out = str(Path(tempfile.mkdtemp(prefix='t-probe-')) / ('acl_%s.json' % role))
        calls, text = [], io.StringIO()
        env = {'ROS_SECURITY_ENABLE': 'true', 'ROS_SECURITY_STRATEGY': 'Enforce', 'D5_ACL_ATTEMPT': ATT}
        with mock.patch.dict(sys.modules, fake_rclpy(role, mode, calls)), mock.patch.dict('os.environ', env), \
                mock.patch.object(probe_tool, 'RECEIVE_S', 0.05), contextlib.redirect_stdout(text):
            code = probe_tool.main(role, out)
        result = json.loads(Path(out + '.probe.json').read_text())
        v = av.role_verdict(role, result, text.getvalue(), {**EXITED, 'returncode': code})
        stages = [json.loads(line)['stage'] for line in Path(out + '.rows.jsonl').read_text().splitlines()]
        return code, result, v, calls, stages

    def test_normal_path_is_positive_control_and_explicit_denial(self):
        for role in av.ROLES:
            code, result, v, calls, stages = self.run_probe(role, 'ok')
            self.assertEqual((code, result['completed'], v['pass']), (0, True, True), v['problems'])
            self.assertNotIn('pass', result)                                    # 확인 도구는 합격을 쓰지 않는다
            self.assertEqual(stages.count('attempt'), len(probe_tool.EXPECT[role]))
            self.assertEqual([t for k, t in calls if k == 'sub'], ['/central/clock_probe_req'] if role == 'edge_clock' else [])
            self.assertTrue(v['unverified'])

    def test_generic_exception_is_not_a_permission_refusal(self):
        for role in av.ROLES:
            code, _, v, _, _ = self.run_probe(role, 'generic')
            self.assertEqual((code, v['exit'], v['pass']), (0, 'EXIT_OK', False))     # 정상 종료했어도 문구 없는 예외는 거부가 아니다
            self.assertTrue(all(p.startswith('DENIAL_NOT_PROVEN') for p in v['problems']), v['problems'])

    def test_initialization_failure_is_neither_refusal_nor_pass(self):
        for role in av.ROLES:
            code, result, v, calls, _ = self.run_probe(role, 'init')
            self.assertEqual((code, result['completed'], result['error'], calls), (1, False, 'RuntimeError', []))
            self.assertFalse(v['pass'])
            for mark in ('PROBE_NOT_COMPLETED:EXIT_ERROR:1', 'PROBE_INCOMPLETE', 'ROWS_DO_NOT_MATCH_CONTRACT'):
                self.assertTrue(any(p.startswith(mark) for p in v['problems']), (mark, v['problems']))
            self.assertFalse(any(p.startswith('CRASH') for p in v['problems']))

    def test_broken_allowed_path_created_denial_and_silence_fail(self):
        for role, mode, mark in (('central_net', 'allowed_fail', 'ALLOWED_NOT_CREATED'), ('edge_clock', 'allowed_fail', 'ALLOWED_NOT_CREATED'),
                                 ('central_net', 'denied_created', 'DENIAL_NOT_PROVEN'), ('edge_clock', 'denied_created', 'DENIAL_NOT_PROVEN'),
                                 ('edge_clock', 'silent', 'POSITIVE_CONTROL_NOT_RECEIVED'),
                                 ('edge_clock', 'foreign', 'POSITIVE_CONTROL_NOT_RECEIVED')):
            _, _, v, _, _ = self.run_probe(role, mode)
            self.assertFalse(v['pass'], (role, mode))
            self.assertTrue(any(p.startswith(mark) for p in v['problems']), (role, mode, v['problems']))


class FakeDriver:
    """clock_scenario.run_inspection이 쓰는 부분만. 증거는 late_polls번째 확인 뒤에 나타난다(None이면 끝내 없음)."""

    def __init__(self, out, late_polls):
        self.out, self.late, self.checks, self.waits, self.commands = Path(out), late_polls, {}, [], []
        self.write([{'event': 'clock_channel_first_heartbeat'}])

    def write(self, events):
        (self.out / 'net_status.jsonl.events').write_text(''.join(json.dumps(e) + '\n' for e in events))

    def until(self, pred, timeout):
        self.waits.append(timeout)
        for n in range(6):
            if pred():
                return True
            if n == self.late:
                self.write([{'event': 'clock_channel_first_heartbeat'}, {'event': 'trace_health_rx', 'accepted': True},
                            {'event': 'trace_probe_rx', 'accepted': True}])
        return bool(pred())

    def spin(self, seconds):
        pass

    def ctl(self, command):
        self.commands.append(command)
        for role in av.ROLES:
            (self.out / ('acl_%s.json' % role)).write_text(json.dumps({'pass': True}))

    def check(self, name, ok, detail=''):
        self.checks[name] = bool(ok)
        return bool(ok)

    def nonzero(self, since=0.0, until=1e12):
        return []


class ScenarioPositiveControlTest(unittest.TestCase):
    def go(self, late):
        d = FakeDriver(tempfile.mkdtemp(prefix='t-scen-'), late)
        with mock.patch.object(clock_scenario, 'check_quiet', lambda d, out, name, *a: d.check(name, True)):
            clock_scenario.run_inspection(d, str(d.out), 'acl')
        return d

    def test_late_evidence_is_awaited_and_required_checks_are_produced(self):
        d = self.go(2)
        self.assertTrue(all(d.checks.values()), d.checks)
        self.assertTrue(set(av.ACL_CHECKS) <= set(d.checks), d.checks)
        self.assertIn(clock_scenario.ACL_EVIDENCE_WAIT_S, d.waits)
        self.assertEqual(d.commands, ['acl_probe'])

    def test_evidence_that_never_arrives_fails_the_positive_control(self):
        d = self.go(None)
        self.assertFalse(d.checks['allowed_roles_deliver_evidence'])


class IngestExitTest(unittest.TestCase):
    def test_only_an_error_exit_can_be_a_refusal(self):
        line = 'clock_pair: ingest exited rc=%d, closing central_net after 0.50 s t_wall=1.0000 t_mono=2.0000'
        for rc in (2, 78, 1):
            self.assertIsNone(av.ingest_exit_problem(line % rc))
        for text in (line % -11, line % 139, line % -6, line % 0, line % 124, '', 'clock_pair: ingest exited', (line % 2) + '\n' + (line % 2)):
            self.assertIsNotNone(av.ingest_exit_problem(text), text)

    def test_identity_must_be_the_single_intended_wrong_one(self):
        self.assertIsNone(av.identity_problem(IDENTITY % 'central_net', 'closed_denied'))
        for text in ('', IDENTITY % 'central_clock_ingest', IDENTITY % 'central_net_x', IDENTITY % 'central_net' + IDENTITY % 'central_clock_ingest',
                     'enclaves/d5/central_net'):
            self.assertIsNotNone(av.identity_problem(text, 'closed_denied'), text)


class GateTest(unittest.TestCase):
    """승인 판정기 main()의 실제 판정 순서. 실행 폴더는 만든 것이다."""

    def closed(self):
        t = tce.GateDecisionTest()
        _, exp, run = t.build(label='ingest_as_central')
        (run / 'edge_out.csv').write_text(''.join('%.3f,0,0\n' % (tce.T + i * 0.02) for i in range(1500)))
        (run / 'net.log').write_text('clock_pair: ingest exited rc=2\n')
        (run / 'ingest.log').write_text(IDENTITY % 'central_net' + CLOCK_DENIAL)
        (run / 'net_status.jsonl.events').write_text('')
        pos = run.parent / 'p-acl'
        pos.mkdir()
        acl_result(pos)
        (pos / 'raw_evidence.json').write_text(json.dumps({'status': 'OK'}))
        (pos / 'env.txt').write_text('run=p-acl scen=clk_acl\n')
        write_roles(pos)
        for folder in (run, pos):
            (folder / 'policy_link.xml').write_text('<policy/>')
            (folder / 'governance_link.xml').write_text('<governance/>')
        return t, exp, run, pos

    def test_closed_denied_passes_only_with_all_evidence(self):
        t, exp, run, _ = self.closed()
        self.assertEqual(t.code(exp, run, 'closed_denied'), 0)

    def test_closed_denied_crash_is_a_crash(self):
        for name, text in (('net.log', 'clock_pair: ingest exited rc=-11\n'), ('net.log', 'clock_pair: ingest exited rc=139\n'),
                           ('ingest.log', IDENTITY % 'central_net' + CLOCK_DENIAL + 'Segmentation fault\n'),
                           ('net.log', 'clock_pair: ingest exited rc=2\nclock_pair: net exited rc=-6\n')):
            t, exp, run, _ = self.closed()
            (run / name).write_text(text)
            self.assertEqual(t.code(exp, run, 'closed_denied'), 34, text)

    def test_closed_denied_without_positive_control_identity_or_denial_stops(self):
        for change in (lambda r, p: (p / 'result.json').write_text(json.dumps({'checks': []})),
                       lambda r, p: acl_result(p, drop='allowed_roles_deliver_evidence'),
                       lambda r, p: acl_result(p, status='FAIL'),
                       lambda r, p: (p / 'raw_evidence.json').write_text(json.dumps({'status': 'FAILED'})),
                       lambda r, p: (p / 'env.txt').write_text('run=p-acl scen=clk_ikill\n'),
                       lambda r, p: (p / 'policy_link.xml').write_text('<other/>'),
                       lambda r, p: (p / 'governance_link.xml').write_text('<other/>'),
                       lambda r, p: (p / 'acl_edge_clock.json.exit.json').write_text(json.dumps({'returncode': -11, 'timed_out': False})),
                       lambda r, p: (p / 'net_status.jsonl.events').write_text(''),
                       lambda r, p: (p / 'acl_edge_clock.json.log').write_text('replaced'),
                       lambda r, p: (r / 'ingest.log').write_text(CLOCK_DENIAL),
                       lambda r, p: (r / 'ingest.log').write_text(IDENTITY % 'central_clock_ingest' + CLOCK_DENIAL),
                       lambda r, p: (r / 'ingest.log').write_text(IDENTITY % 'central_net' + 'clock_ingest: initialization or transport failure\n'),
                       lambda r, p: (r / 'ingest.log').write_text(IDENTITY % 'central_net' + 'rt/edge/other topic not found in allow rule.\n'),
                       lambda r, p: (r / 'net.log').write_text('clock_pair: ingest exited rc=0\n')):
            t, exp, run, pos = self.closed()
            change(run, pos)
            self.assertEqual(t.code(exp, run, 'closed_denied'), 24)

    def test_closed_denied_any_missing_required_file_cannot_pass(self):
        names = [('run', n) for n in ('ingest.log', 'net.log', 'policy_link.xml', 'governance_link.xml', 'result.json', 'raw_evidence.json',
                                      'edge_out.csv', 'runner.log', 'env.txt')]
        names += [('pos', n) for n in ('result.json', 'raw_evidence.json', 'env.txt', 'policy_link.xml', 'governance_link.xml')]
        names += [('pos', 'acl_%s.json.%s' % (r, s)) for r in av.ROLES for s in ('probe.json', 'log', 'exit.json')]
        for where, name in names:
            t, exp, run, pos = self.closed()
            hide((run if where == 'run' else pos) / name)
            self.assertNotEqual(t.code(exp, run, 'closed_denied'), 0, (where, name))

    def check_run(self, label='acl', scen='clk_acl', **over):
        t = tce.GateDecisionTest()
        _, exp, run = t.build(label=label)
        (run / 'env.txt').write_text('run=%s scen=%s\n' % (run.name, scen))
        acl_result(run)
        write_roles(run, **over)
        return t, exp, run

    def gate_output(self, exp, run, kind):
        out = io.StringIO()
        old_root, old_argv = tce.s4c_gate.base.ROOT, sys.argv
        tce.s4c_gate.base.ROOT, sys.argv = exp, ['s4c_gate.py', str(run), 'baseline/m', kind]
        try:
            with contextlib.redirect_stdout(out):
                tce.s4c_gate.main()
            return 0, out.getvalue()
        except SystemExit as exc:
            return exc.code, out.getvalue()
        finally:
            tce.s4c_gate.base.ROOT, sys.argv = old_root, old_argv

    def test_acl_check_run_rejudges_raw_files_and_reports_unmet_contract(self):
        _, exp, run = self.check_run()
        code, text = self.gate_output(exp, run, 'check')
        self.assertEqual(code, 0, text)
        self.assertIn('subscribe_denial=NOT_VERIFIED contract=UNMET', text)
        for over, want in (({'central_net_log': ''}, 24), ({'edge_clock_exit': {'returncode': -11}}, 34),
                           ({'edge_clock_exit': {'output_drained': False}}, 24), ({'edge_clock_attempt': 'p-acl:ffffffffffffffff'}, 24),
                           ({'central_net_attempt': 'old-acl:0123456789abcdef', 'edge_clock_attempt': 'old-acl:0123456789abcdef'}, 24),
                           ({'central_net_exit': {'log_sha256': '0' * 64}}, 24), ({'edge_clock_exit': {'probe_sha256': None}}, 24),
                           ({'central_net_log': DENY % '/edge/clock_health' + '\nSegmentation fault'}, 34)):
            _, exp, run = self.check_run(**over)
            code, text = self.gate_output(exp, run, 'check')
            self.assertEqual(code, want, (over, text))
            self.assertNotIn('S4C_ACL_CONTRACT', text)
        t, exp, run = self.check_run()
        (run / 'result.json').write_text(json.dumps({'checks': [{'name': 'acl_edge_clock_passed', 'status': 'FAIL'}]}))
        (run / 'acl_probe.log').write_text('timeout: the monitored command dumped core\n')
        self.assertEqual(t.code(exp, run, 'check'), 34)

    def test_acl_check_run_needs_every_required_check_and_file(self):
        for name in av.ACL_CHECKS:
            for kwargs in ({'drop': name}, {'repeat': name}):
                t, exp, run = self.check_run()
                acl_result(run, **kwargs)
                self.assertEqual(t.code(exp, run, 'check'), 24, kwargs)
        for name in ['env.txt', 'result.json'] + ['acl_%s.json.%s' % (r, s) for r in av.ROLES for s in ('probe.json', 'log', 'exit.json')]:
            t, exp, run = self.check_run()
            hide(run / name)
            self.assertNotEqual(t.code(exp, run, 'check'), 0, name)

    def test_allowed_delivery_must_be_accepted_shortly_before_the_attempt(self):
        def events(*rows):
            return ''.join(json.dumps(r) + '\n' for r in ({'event': 'clock_channel_first_heartbeat', 't_mono': 1.0},) + rows)

        def pair(t, accepted=True):
            return [{'event': n, 'accepted': accepted, 't_wall': t} for n in ('trace_health_rx', 'trace_probe_rx')]
        for rows, code in ((pair(STARTED - 1), 0), (pair(STARTED - 1, False), 24), (pair(STARTED + 1), 24),
                           (pair(STARTED - av.DELIVERY_WINDOW_S - 1), 24), (pair(STARTED - 1)[:1], 24), ([], 24)):
            t, exp, run = self.check_run()
            (run / 'net_status.jsonl.events').write_text(events(*rows))
            self.assertEqual(t.code(exp, run, 'check'), code, rows)

    def test_check_kind_cannot_skip_acl_judgement_through_the_scenario_record(self):
        for label, scen in (('acl', 'clk_fdaudit'), ('acl', 'clk_ikill'), ('fdaudit', 'clk_acl'), ('acl', 'other')):
            t, exp, run = self.check_run(label=label, scen=scen)
            self.assertEqual(t.code(exp, run, 'check'), 24, (label, scen))
        t, exp, run = self.check_run(label='fdaudit', scen='clk_fdaudit')
        self.assertEqual(t.code(exp, run, 'check'), 0)

    def test_raw_preservation_stays_a_separate_earlier_verdict(self):
        t, exp, run = self.check_run(edge_clock_exit={'returncode': -11})
        record = json.loads((run / 'raw_evidence.json').read_text())
        record['status'] = 'FAILED'
        (run / 'raw_evidence.json').write_text(json.dumps(record))
        self.assertEqual(t.code(exp, run, 'check'), 20)                  # 보존 실패가 먼저. 접근 통제 판정이 보존 계약을 바꾸지 않는다
        self.assertEqual(evidence_rules.REQUIRED, {'ipc': ('link.pcap',), 'fleet': ('data/fleet.db', 'agent_state/*_commands.json')})


CHILD = """
import json, os, signal, sys, time
sys.path.insert(0, sys.argv[1])
import clock_acl_probe as p                                     # -I에서도 환경변수는 읽힌다
out, mode = sys.argv[2], sys.argv[3]
role = 'central_net'
attempt = os.environ.get('D5_ACL_ATTEMPT', '')
rows = [{'kind': k, 'topic': t, 'expected': e, 'created': e} for k, t, e in p.EXPECT[role]]
for k, t, e in p.EXPECT[role]:
    if not e:
        print('rt%s topic not found in allow rule. keystore=/tmp/d5sec-AbC123/ks' % t, flush=True)
if mode == 'crash':
    os.kill(os.getpid(), signal.SIGKILL)
if mode == 'hang':
    time.sleep(30)
if mode == 'init':
    raise RuntimeError('initialization failed')
if mode != 'noresult':
    open(out + '.probe.json', 'x').write(json.dumps({'role': role, 'secure': True, 'completed': True, 'error': None, 'rows': rows,
                                                    'attempt': attempt, 'marker_sent': 1}))
if mode == 'exit139':
    sys.exit(139)
"""


class SupervisorTest(unittest.TestCase):
    def go(self, mode, timeout=20):
        out = str(Path(tempfile.mkdtemp(prefix='t-acl-')) / 'acl_central_net.json')
        cmd = [sys.executable, '-I', '-B', '-c', CHILD, str(ROOT / 'tests/vnet'), out, mode]
        with mock.patch.dict(os.environ, {'D5_ACL_ATTEMPT': ATT}), contextlib.redirect_stdout(io.StringIO()):
            code = acl_supervise.supervise('central_net', out, cmd, timeout)
        return code, out, json.loads(Path(out).read_text()), cmd

    def test_normal_child_passes_and_keystore_path_is_hidden(self):
        code, out, v, cmd = self.go('ok')
        self.assertEqual((code, v['pass'], v['exit']), (0, True, 'EXIT_OK'), v['problems'])
        log = Path(out + '.log').read_text()
        self.assertNotIn('d5sec-AbC123', log)
        self.assertIn('d5sec-***', log)
        record = json.loads(Path(out + '.exit.json').read_text())
        self.assertEqual((record['attempt'], record['output_drained']), (ATT, True))
        self.assertEqual(av.binding_problems(out, 'central_net', record), [])
        with open(out + '.log', 'a') as f:
            f.write('appended later')
        self.assertEqual(av.binding_problems(out, 'central_net', record), ['ATTEMPT_FILE_MISMATCH:.log'])
        with mock.patch.dict(os.environ, {'D5_ACL_ATTEMPT': ATT}), contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(acl_supervise.supervise('central_net', out, cmd), 2)     # 덮어쓰지 않는다

    def test_supervisor_refuses_to_start_without_an_attempt_id(self):
        for value in ('', 'p-acl', 'p-acl:zz'):
            out = str(Path(tempfile.mkdtemp(prefix='t-acl-')) / 'acl_central_net.json')
            with mock.patch.dict(os.environ, {'D5_ACL_ATTEMPT': value}), contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(acl_supervise.supervise('central_net', out, [sys.executable, '-c', 'pass']), 2)
            self.assertFalse(Path(out + '.log').exists())

    def test_abnormal_children_fail_although_denial_text_was_written(self):
        for mode, exit_kind, mark in (('crash', 'SIGNAL:9', 'CRASH'), ('exit139', 'SIGNAL:11', 'CRASH'),
                                      ('init', 'EXIT_ERROR:1', 'PROBE_NOT_COMPLETED'), ('noresult', 'EXIT_OK', 'NO_PROBE_RESULT')):
            code, out, v, _ = self.go(mode)
            self.assertEqual((code, v['pass'], v['exit']), (1, False, exit_kind), mode)
            self.assertTrue(any(p.startswith(mark) for p in v['problems']), (mode, v['problems']))
            self.assertIn('allow rule', Path(out + '.log').read_text())

    def test_hanging_child_is_stopped_and_fails(self):
        code, _, v, _ = self.go('hang', timeout=2)
        self.assertEqual((code, v['pass'], v['exit']), (1, False, 'TIMEOUT'))


if __name__ == '__main__':
    unittest.main(verbosity=1)
