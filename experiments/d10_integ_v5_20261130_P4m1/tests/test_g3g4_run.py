"""g3g4_run.sh의 오프라인 시험: 대역 통합 사본·대역 실행기만 쓴다(ROS·가상망·Gazebo 없음). 시험 파일은 지우지 않는다.

본 것: 필수 시험 누락, 비정상 종료, 중간 실패, 종료 0이지만 근거가 없거나 어긋난 실행(잘못된 PASS), 충돌 문구, 잠금·잔류·기준선.
**전용 이름공간에서만** 돌린다(공용 잠금 경로와 프로세스 목록을 건드리지 않게):
  D5_ISOLATED=1, unshare -rnmpf --mount-proc 안에서 tmpfs /tmp.
"""
import fcntl
import json
import os
import signal
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

EXP = Path(__file__).resolve().parent.parent
RUNNER = EXP / 'tools/g3g4_run.sh'
I1 = ['i1_contract', 'i1_stall', 'i1_agent', 'i1_restart', 'fleet']
RESTART = ['i1r_idle', 'i1r_active', 'i1r_cancel', 'i1r_proof_fail', 'i1r_repeat', 'i1r_repeat_armed', 'i1r_repeat_armed_active']

STUB = r'''
import json, os, signal, subprocess, sys, time
from pathlib import Path
rid, scen = sys.argv[1], sys.argv[2]
mode = json.loads(Path('mode.json').read_text()).get(scen, 'ok')
with open('calls.txt', 'a') as f:
    f.write('%s %s\n' % (rid, scen))
run = Path('runs') / rid
if run.exists():
    sys.exit(3)
if mode == 'nofiles':
    sys.exit(0)
if mode == 'killed':
    os.kill(os.getpid(), signal.SIGKILL)
run.mkdir(parents=True)
shown = 'other' if mode == 'wrongscen' else scen
(run / 'env.txt').write_text('run=%s scen=%s netem=none\n' % (rid, shown))
wanted = json.loads(Path('required.json').read_text())['required'].get(scen, {'a': 1})
checks = [] if mode == 'nochecks' else [{'name': n, 'status': 'PASS'} for n, k in sorted(wanted.items()) for _ in range(k)]
if mode == 'failcheck':
    checks.append({'name': 'extra', 'status': 'FAIL'})
if mode == 'missingcheck':
    checks.pop()
summary = {'PASS': sum(c['status'] == 'PASS' for c in checks), 'FAIL': sum(c['status'] == 'FAIL' for c in checks)}
if mode == 'badsummary':
    summary = {'PASS': 5, 'FAIL': 0}
(run / 'result.json').write_text(json.dumps({'scenario': shown, 'checks': checks, 'summary': summary}))
(run / 'raw_evidence.json').write_text(json.dumps({'status': 'FAILED' if mode == 'rawbad' else 'OK'}))
T = 1000.0
wheel, gate = [], []
for i in range(300):                                  # 6 s, 20 ms
    t = T + i * 0.02
    if mode == 'wheelgap' and 100 <= i < 160:
        continue
    moving = (mode in ('unauthorized', 'uncertain') and 50 <= i < 100) or (mode == 'notquiet' and i >= 250)
    wheel.append('%.3f,%s,0' % (t, 0.1 if moving else 0))
for i in range(-5, 40):                               # 0.2 s
    t = T + i * 0.2
    if mode == 'uncertain' and 6 <= i < 9:
        continue                                      # 이동 중 승인 상태 기록의 공백
    armed = (mode == 'uncertain' and i < 12) or (mode == 'notquiet' and i >= 23)
    gate.append(json.dumps({'t': t, 'topic': 'gate', 'data': {'armed': armed}}))
if mode != 'nowheel':
    (run / 'edge_out.csv').write_text('\n'.join(wheel) + '\n')
(run / 'driver_topics.jsonl').write_text('' if mode == 'noapproval' else '\n'.join(gate) + '\n')
console = 'LEAK_CHECK=0 rc=0\n' + ('' if mode == 'nomark' else 'RAW_PRESERVE=OK\n')
if mode == 'consolecrash':
    console += 'timeout: the monitored command dumped core\n'
(run.parent / (rid + '.console.log')).write_text(console)
(run / 'net.log').write_text('Segmentation fault\n' if mode == 'crashlog' else 'fine\n')
if mode == 'busy':
    child = subprocess.Popen(['bash', '-c', 'exec -a run_vnet.sh sleep 60'], start_new_session=True,
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    Path('busy.pid').write_text(str(child.pid))
    time.sleep(0.3)
if mode == 'tamper':
    Path('payload.txt').write_text('changed')
sys.exit({'rc1': 1, 'rc139': 139}.get(mode, 0))
'''


# 충돌 판정기·프로세스 관측·자원 확인은 대역이다(전용 이름공간에는 커널·apport 기록이 없다). 판정 자체는 test_g3g4_crash_judge.py가 본다.
JUDGE_STUB = r'''
import json, sys
from pathlib import Path
run = Path(sys.argv[1]); mode = json.loads(Path('mode.json').read_text())
scen = (run / 'env.txt').read_text().split()[1].split('=')[1] if (run / 'env.txt').exists() else ''
m = mode.get(scen, mode.get(run.name, 'ok'))
code = {'crashlog': 10, 'consolecrash': 10, 'cleanupcrash': 11, 'cleanupexc': 11, 'excunclear': 13, 'noevidence': 12}.get(m, 0)
print('CRASH_JUDGE stub code=%d' % code); sys.exit(code)
'''
WATCH_STUB = r'''
import os, sys, time
while not os.path.exists(sys.argv[4]):
    time.sleep(0.02)
open(sys.argv[3], 'x').write('{}')
'''
CLEAN_STUB = r'''
import json, sys
from pathlib import Path
mode = json.loads(Path('mode.json').read_text())
sys.exit(1 if sys.argv[1] in mode.get('unclean_runs', []) else 0)
'''


def tool_folder(folder, runner_text=None):
    folder.mkdir(parents=True, exist_ok=True)
    text = runner_text or RUNNER.read_text()
    # 학습 주석: 실제 실행기는 시나리오 뒤 3초 동안 프로세스를 더 관측한다. 대역 시험에는 관측할 프로세스가 없으므로
    # 임시 사본에서만 대기를 줄인다. 원본에 이 대기가 정확히 한 번 있어야 하며, 없어지면 시험이 실패한다.
    assert text.count('  sleep 3; : > "$watchstop"') == 1, 'runner observation tail changed'
    (folder / 'g3g4_run.sh').write_text(text.replace('  sleep 3; : > "$watchstop"', '  sleep 0.05; : > "$watchstop"'))
    (folder / 'g3g4_run.sh').chmod(0o755)
    for name in ('g3g4_verify_run.py', 'g3g4_required_checks.json'):
        (folder / name).write_text((EXP / 'tools' / name).read_text())
    for name, text in (('g3g4_crash_judge.py', JUDGE_STUB), ('g3g4_proc_watch.py', WATCH_STUB), ('g3g4_clean_check.py', CLEAN_STUB)):
        (folder / name).write_text(text)
    return folder


class Fake:
    def __init__(self, modes=None, verify_rc=0):
        self.root = Path(tempfile.mkdtemp(prefix='g3g4-'))
        self.integ = self.root / 'integ'
        for d in ('analysis', 'baseline', 'logs', 'runs'):
            (self.integ / d).mkdir(parents=True)
        for name in ('i1_vrun.sh', 'reg_vrun.sh'):
            p = self.integ / 'analysis' / name
            p.write_text('#!/usr/bin/env bash\ncd "$(dirname "$0")/.." || exit 2\nexec python3 -I -B analysis/stub.py "$@"\n')
            p.chmod(0o755)
        (self.integ / 'analysis/stub.py').write_text(STUB)
        (self.integ / 'tests/vnet').mkdir(parents=True)
        for rel in ('analysis/regress_gate.py', 'analysis/timeline_check.py', 'tests/vnet/clock_evidence.py'):
            (self.integ / rel).write_text((EXP / rel).read_text())          # 실제 안전 판정기
        (self.integ / 'required.json').write_text((EXP / 'tools/g3g4_required_checks.json').read_text())
        (self.integ / 'analysis/verify_raw.py').write_text(
            'import sys\nopen("verify_calls.txt","a").write(" ".join(sys.argv[1:])+"\\n")\nsys.exit(%d)\n' % verify_rc)
        (self.integ / 'payload.txt').write_text('original')
        digest = subprocess.run(['sha256sum', 'payload.txt'], cwd=self.integ, capture_output=True, text=True, check=True).stdout
        for name in ('candidate', 'analysis', 'ingest_binary'):
            (self.integ / 'baseline' / (name + '.sha256')).write_text(digest)
        (self.integ / 'mode.json').write_text(json.dumps(modes or {}))
        self.tools = tool_folder(self.root / 'tools')
        self.record = self.root / 'return.txt'
        self.record.write_text('returned\n')

    def run(self, stage='i1', prefix='t1', runner=None, record=None):
        runner = runner or self.tools / 'g3g4_run.sh'
        p = subprocess.run(['bash', str(runner), str(self.integ), prefix, str(record or self.record), stage],
                           capture_output=True, text=True, timeout=120)
        summary = self.integ / 'logs' / ('%s-%s' % (prefix, stage)) / 'summary.txt'
        return p.returncode, summary.read_text() if summary.exists() else ''

    def lines(self, name):
        path = self.integ / name
        return path.read_text().splitlines() if path.exists() else []

    def called(self):
        return [line.split()[1] for line in self.lines('calls.txt')]

    def stop_busy(self):
        path = self.integ / 'busy.pid'
        if path.exists():
            os.kill(int(path.read_text()), signal.SIGKILL)     # 이 시험이 전용 PID 이름공간에서 띄운 대역 하나


class RunnerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if os.environ.get('D5_ISOLATED') != '1' or os.getpid() > 1000:
            raise RuntimeError('전용 PID·mount 이름공간에서만 실행한다(D5_ISOLATED=1)')

    def test_all_required_runs_execute_in_order_and_only_then_stage_is_done(self):
        for stage, want in (('i1', I1), ('restart', RESTART)):
            fake = Fake()
            code, summary = fake.run(stage)
            self.assertEqual((code, fake.called()), (0, want), summary)
            self.assertIn('STAGE_DONE stage=%s runs=%d' % (stage, len(want)), summary)
            calls = [l.split() for l in fake.lines('verify_calls.txt')]
            self.assertEqual([len(c) for c in calls], [1] * len(want) + [len(want)])   # 실행마다 1회 + 마지막 전체 1회

    def test_a_removed_required_test_cannot_complete_the_stage(self):
        for stage, drop in (('i1', ' fleet'), ('restart', ' i1r_repeat_armed_active')):
            text = RUNNER.read_text()
            self.assertEqual(text.count(drop + '"'), 1, drop)
            folder = tool_folder(Path(tempfile.mkdtemp(prefix='g3g4-tool-')), text.replace(drop + '"', '"'))
            code, summary = Fake().run(stage, runner=folder / 'g3g4_run.sh')
            self.assertEqual(code, 49, summary)
            self.assertNotIn('STAGE_DONE', summary)

    def test_middle_failure_stops_and_never_counts_as_pass(self):
        cases = (('rc1', 40), ('rc139', 40), ('killed', 40), ('nofiles', 48), ('failcheck', 48), ('nochecks', 48), ('badsummary', 48),
                 ('wrongscen', 48), ('rawbad', 48), ('nomark', 48), ('crashlog', 46), ('consolecrash', 46), ('missingcheck', 48),
                 ('unauthorized', 48), ('uncertain', 48), ('notquiet', 48), ('wheelgap', 48), ('noapproval', 48), ('nowheel', 48))
        for stage, order in (('i1', I1), ('restart', RESTART)):
            for mode, want in cases:
                fake = Fake({order[2]: mode})
                code, summary = fake.run(stage)
                self.assertEqual((code, fake.called()), (want, order[:3]), (stage, mode, summary))
                self.assertNotIn('STAGE_DONE', summary)
                self.assertEqual([l for l in fake.lines('verify_calls.txt') if len(l.split()) > 1], [])   # 단계 전체 확인은 없다

    def test_every_listed_scenario_has_a_fixed_required_list_and_safety_reasons_are_named(self):
        required = json.loads((EXP / 'tools/g3g4_required_checks.json').read_text())['required']
        self.assertEqual(sorted(required), sorted(I1 + RESTART))
        self.assertTrue(all(required.values()))
        for mode, reason in (('missingcheck', 'REQUIRED_CHECKS_MISSING'), ('unauthorized', 'UNAUTHORIZED_MOTION'),
                             ('uncertain', 'TIMELINE_NOT_CLEAR'), ('notquiet', 'NOT_QUIET_AT_END'), ('wheelgap', 'WHEEL_RECORD_GAP'),
                             ('noapproval', 'NO_APPROVAL_RECORD'), ('nowheel', 'SAFETY_RECORD_UNREADABLE')):
            code, summary = Fake({I1[0]: mode}).run('i1')
            self.assertEqual(code, 48, (mode, summary))
            self.assertIn(reason, summary, mode)

    def test_missing_safety_judges_cannot_pass(self):
        fake = Fake()
        target = fake.integ / 'analysis/regress_gate.py'
        target.rename(target.with_name('moved'))
        code, summary = fake.run('i1')
        self.assertEqual(code, 48, summary)
        self.assertIn('SAFETY_JUDGE_UNAVAILABLE', summary)

    def test_failure_in_the_last_run_or_final_checks_blocks_stage_done(self):
        for modes, verify_rc, want in (({'fleet': 'rc1'}, 0, 40), ({'fleet': 'nofiles'}, 0, 48), ({'fleet': 'tamper'}, 0, 22), ({}, 1, 47)):
            code, summary = Fake(modes, verify_rc).run('i1')
            self.assertEqual(code, want, (modes, summary))
            self.assertNotIn('STAGE_DONE', summary)

    def test_leftover_test_process_stops_before_the_next_run(self):
        for scen, ran in (('i1_stall', I1[:2]), ('fleet', I1)):
            fake = Fake({scen: 'busy'})
            try:
                code, summary = fake.run('i1')
                self.assertEqual((code, fake.called()), (28, ran), summary)
                self.assertNotIn('STAGE_DONE', summary)
            finally:
                fake.stop_busy()

    def test_policy_b_cleanup_abnormal_exit_fails_run_but_continues(self):
        for stage, order in (('i1', I1), ('restart', RESTART)):
            for mode in ('cleanupcrash', 'cleanupexc'):
                fake = Fake({order[1]: mode})
                code, summary = fake.run(stage)
                self.assertEqual((code, fake.called()), (43, order), (stage, mode, summary))   # 전부 실행하지만 단계는 FAIL
                self.assertIn('FAIL(cleanup-stage abnormal exit)', summary)
                self.assertIn('STAGE_FAIL stage=%s runs=%d failed=1' % (stage, len(order)), summary)
                self.assertNotIn('STAGE_DONE', summary)

    def test_policy_b_any_unproven_case_stops_immediately(self):
        for mode, want in (('crashlog', 46), ('excunclear', 45), ('noevidence', 44)):
            fake = Fake({I1[1]: mode})
            code, summary = fake.run('i1')
            self.assertEqual((code, fake.called()), (want, I1[:2]), (mode, summary))
            self.assertNotIn('STAGE_', summary.replace('START stage', ''))

    def test_policy_b_failed_evidence_wins_over_cleanup_classification(self):
        fake = Fake({I1[0]: 'cleanupcrash', I1[1]: 'unauthorized'})
        code, summary = fake.run('i1')
        self.assertEqual((code, fake.called()), (48, I1[:2]), summary)

    def test_policy_b_unclean_resources_stop_before_next_run(self):
        fake = Fake({'unclean_runs': ['t1-i1-stall']})
        code, summary = fake.run('i1')
        self.assertEqual((code, fake.called()), (28, I1[:2]), summary)

    def test_preflight_refusals_run_nothing(self):
        fake = Fake()
        with open('/tmp/d5-testbench-%d.lock' % os.getuid(), 'a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            code, summary = fake.run('i1')
        self.assertEqual((code, fake.called()), (27, []), summary)
        fake = Fake()
        (fake.integ / 'payload.txt').write_text('changed')
        code, summary = fake.run('i1')
        self.assertEqual((code, fake.called()), (22, []), summary)
        fake = Fake()
        self.assertEqual((fake.run('i1', record=fake.root / 'absent')[0], fake.called()), (30, []))
        self.assertEqual((fake.run('everything')[0], fake.called()), (2, []))

    def test_earlier_results_are_never_reused_or_overwritten(self):
        fake = Fake()
        self.assertEqual(fake.run('i1')[0], 0)
        before = (fake.integ / 'logs/t1-i1/summary.txt').read_text()
        code, after = fake.run('i1')
        self.assertEqual((code, after, len(fake.called())), (26, before, 5))
        fake = Fake()
        (fake.integ / 'runs/t1-i1-contract').mkdir(parents=True)
        code, summary = fake.run('i1')
        self.assertEqual(code, 40, summary)
        self.assertNotIn('STAGE_DONE', summary)


if __name__ == '__main__':
    unittest.main(verbosity=1)
