"""boundary_strict.sh·strict_check.py의 판정 조건 확인(ROS 없음, 합성 기록·대역 도구). 만든 폴더는 지우지 않는다."""
import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

F8 = Path('/home/USER_NAME/school/2026-2/Capstone1_limo/experiments/d5_clk_4c_fix_20261129_F8n6')
PIN, OTHER = 'aaaaaaaa', 'bbbbbbbb'


def fixture(run, latch='graph', accepted=False, taken=False, fail=False, trace=True, log=True, theirs=OTHER):
    run.mkdir(parents=True)
    rogue = run.name.endswith('-rogue')
    detail = "{'outcome': '%s', 'sent': 1}" % ('BINDING_REJECTED' if latch.startswith('binding') else 'GRAPH_BLOCKED')
    checks = [{'name': 'unverified_responder_never_accepted', 'status': 'PASS', 'detail': detail},
              {'name': 'detected_with_expected_reason', 'status': 'FAIL' if fail else 'PASS', 'detail': ''}]
    (run / 'result.json').write_text(json.dumps({'checks': checks}))
    if log and rogue:
        (run / 'clock_rogue.log').write_text('clock_rogue: ready session=%s\nclock_rogue: REPLY {"t2_mono_ns": 7, "session": "%s"}\n' % (theirs, theirs))
    if log and not rogue:
        (run / 'clock_second.log').write_text('edge_clock: TRACE {"stage": "node_ready", "session": "%s"}\n'
                                              'edge_clock: TRACE {"stage": "probe_reply", "t2_mono_ns": 7, "session": "%s"}\n' % (theirs, theirs))
        (run / 'clock_edge_second.json').write_text('{"wall_bias_ns": 5000000}')
    (run / 'clock.log').write_text('edge_clock: TRACE {"stage": "node_ready", "session": "%s"}\n' % PIN)
    ev = []
    if trace:
        ev.append({'event': 'trace_health_rx', 'session': PIN, 'accepted': True, 'taken': True, 'bind_reason': None})
    if taken:
        ev.append({'event': 'trace_health_rx', 'session': theirs, 'accepted': False, 'taken': True, 'bind_reason': None})
    if accepted:
        ev.append({'event': 'trace_probe_rx', 't2_mono_ns': 7, 'accepted': True, 'reject': []})
    ev.append({'event': 'clock_channel_fault', 'reason': 'EDGE_SESSION_CHANGED', 'detail': latch})
    if latch.startswith('binding'):
        ev.append({'event': 'trace_probe_rx', 't2_mono_ns': 7, 'accepted': False, 'reject': ['EDGE_SESSION_CHANGED']})
    elif not accepted:
        ev.append({'event': 'trace_drained_probe', 't2_mono_ns': 7, 'session': theirs})
    (run / 'net_status.jsonl.events').write_text(''.join(json.dumps(e) + '\n' for e in ev))
    return run


def make_vrun(run_id):
    run = Path('runs') / run_id
    if run_id.endswith(('-rogue', '-second_bias')):
        fixture(run, fail=os.environ.get('T_CHECK_FAIL') == run_id.split('-', 1)[1])
    else:
        run.mkdir(parents=True)
        status = 'FAIL' if os.environ.get('T_CHECK_FAIL') == run_id.split('-', 1)[1] else 'PASS'
        (run / 'result.json').write_text(json.dumps({'checks': [{'name': 'a', 'status': status, 'detail': ''}]}))


if sys.argv[1:2] == ['--vrun']:             # 대역 vrun.sh로 불린 경우: 기록만 만들고 끝낸다
    make_vrun(sys.argv[2])
    sys.exit(0)
BASE = Path(tempfile.mkdtemp(prefix='strict_', dir=Path(__file__).parent))


def strict(*args):
    p = subprocess.run([sys.executable, '-I', '-B', str(F8 / 'evidence_smoke/strict_check.py'), *map(str, args)], capture_output=True, text=True)
    return p.returncode, p.stdout + p.stderr


def report(out):
    return json.loads(next(l for l in out.splitlines() if l.startswith('STRICT_RESPONDER ')).split(' ', 1)[1])


results = []


def expect(name, ok, note=''):
    results.append(bool(ok))
    print('%s %s %s' % ('PASS' if ok else 'FAIL', name, '' if ok else note))


for suffix in ('rogue', 'second_bias'):
    for case, kw, code in (('graph', {}, 0), ('binding', {'latch': 'binding probe'}, 0), ('accepted', {'accepted': True}, 40),
                           ('check_fail', {'fail': True}, 40), ('no_trace', {'trace': False}, 40), ('no_log', {'log': False}, 40),
                           ('same_session', {'theirs': PIN}, 40)):
        rc, out = strict('run', fixture(BASE / ('%s_%s' % (case, suffix)) / ('t-' + suffix), **kw), 'discovery')
        expect('run %s %s -> %d' % (suffix, case, code), rc == code, (rc, out[-400:]))
        if case in ('graph', 'binding'):
            r = report(out)
            expect('  4구분 %s %s' % (suffix, case),
                   r['graph_safety_block'] == (case == 'graph') and r['session_binding_reject_after_receive'] == (case == 'binding')
                   and r['participant_binding_reject'] == r['writer_binding_reject'] == 'NOT_VERIFIED'
                   and r['actually_received'] and r['unauthorized_in_monitor'] == 0 and r['bias_ns'], r)
rc, out = strict('run', fixture(BASE / 'taken' / 't-second_bias', taken=True), 'discovery')
expect('run second_bias health taken by monitor -> 40', rc == 40 and 'unauthorized' in out, (rc, out[-300:]))
d = BASE / 'plain' / 't-acl'
d.mkdir(parents=True)
(d / 'result.json').write_text(json.dumps({'checks': [{'name': 'a', 'status': 'PASS', 'detail': ''}]}))
expect('run check kind pass -> 0', strict('run', d, 'check')[0] == 0)
(d / 'result.json').write_text(json.dumps({'checks': []}))
expect('run empty checks -> 40', strict('run', d, 'check')[0] == 40)
for case, kw in (('graph_graph', ({}, {})), ('binding_graph', ({'latch': 'binding probe'}, {}))):
    a = fixture(BASE / ('stage_' + case) / 't-rogue', **kw[0])
    b = fixture(BASE / ('stage_' + case) / 't-second_bias', **kw[1])
    rc, out = strict('stage', a, b)
    expect('stage %s -> 41 UNMET (참가자·writer 미검증)' % case, rc == 41 and 'contract=UNMET participant=NOT_VERIFIED writer=NOT_VERIFIED' in out, (rc, out[-400:]))

# ---- 실행기 흐름: 대역 도구로 실제 boundary_strict.sh를 돌린다(공용 잠금은 순간 확인만 한다) ----
def wrapper(case, env=None, record=True, preexisting=False):
    exp = BASE / ('wrap_' + case)
    for sub in ('evidence_smoke', 'analysis', 'tests/vnet', 'baseline', 'runs'):
        (exp / sub).mkdir(parents=True)
    for f in ('boundary_strict.sh', 'strict_check.py'):
        shutil.copy(F8 / 'evidence_smoke' / f, exp / 'evidence_smoke' / f)
    (exp / 'tests/vnet/preflight.py').write_text('import os,sys\nsys.exit(int(os.environ.get("T_PREFLIGHT","0")))\n')
    (exp / 'analysis/libwatch.py').write_text('import os,sys,time\nwhile not os.path.exists(sys.argv[3]): time.sleep(0.05)\n')
    (exp / 'analysis/s4c_gate.py').write_text('import os,sys\nsys.exit(23 if os.environ.get("T_GATE_FAIL") and sys.argv[1].endswith(os.environ["T_GATE_FAIL"]) else 0)\n')
    vrun = exp / 'analysis/vrun.sh'
    vrun.write_text('#!/usr/bin/env bash\necho "$@" >> calls.txt\nexec python3 -I -B "%s" --vrun "$1"\n' % __file__)
    vrun.chmod(0o755)
    (exp / 'return.txt').write_text('returned\n')
    if preexisting:
        (exp / 'runs/w-acl').mkdir()
    p = subprocess.run(['bash', str(exp / 'evidence_smoke/boundary_strict.sh'), 'w', str(exp / ('return.txt' if record else 'none.txt'))],
                       capture_output=True, text=True, env={**os.environ, **(env or {})}, timeout=60)
    calls = (exp / 'calls.txt').read_text().splitlines() if (exp / 'calls.txt').exists() else []
    return p.returncode, p.stdout + p.stderr, calls


ALL = ['w-acl', 'w-ingest_as_central', 'w-ingest_missing', 'w-rogue', 'w-second_bias']
for case, kw, rc_want, n, text in (
        ('all_pass', {}, 41, 5, 'S4C_STAGE_DONE boundary runs=5 contract_exit=41'),
        ('gate_fail_third', {'env': {'T_GATE_FAIL': '-ingest_missing'}}, 23, 3, 'reason=gate'),
        ('check_fail_rogue', {'env': {'T_CHECK_FAIL': 'rogue'}}, 40, 4, 'reason=strict'),
        ('check_fail_first', {'env': {'T_CHECK_FAIL': 'acl'}}, 40, 1, 'reason=strict'),
        ('no_return_record', {'record': False}, 30, 0, 'resource return record not found'),
        ('preflight_fail', {'env': {'T_PREFLIGHT': '1'}}, 31, 0, 'preflight failed'),
        ('existing_run', {'preexisting': True}, 26, 0, 'run ID already exists')):
    rc, out, calls = wrapper(case, **kw)
    expect('wrapper %s -> %d, vrun %d회' % (case, rc_want, n),
           rc == rc_want and len(calls) == n and [c.split()[0] for c in calls] == ALL[:n] and text in out, (rc, calls, out[-600:]))
    if case == 'all_pass':
        for c in calls:
            print('   call:', c)
print('TOTAL %d PASS %d FAIL %d  (dir %s)' % (len(results), sum(results), len(results) - sum(results), BASE))
sys.exit(0 if all(results) else 1)
