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
checks = [] if mode == 'nochecks' else [{'name': 'a', 'status': 'FAIL' if mode == 'failcheck' else 'PASS'}]
summary = {'PASS': sum(c['status'] == 'PASS' for c in checks), 'FAIL': sum(c['status'] == 'FAIL' for c in checks)}
if mode == 'badsummary':
    summary = {'PASS': 5, 'FAIL': 0}
(run / 'result.json').write_text(json.dumps({'scenario': shown, 'checks': checks, 'summary': summary}))
(run / 'raw_evidence.json').write_text(json.dumps({'status': 'FAILED' if mode == 'rawbad' else 'OK'}))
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
        (self.integ / 'analysis/verify_raw.py').write_text(
            'import sys\nopen("verify_calls.txt","a").write(" ".join(sys.argv[1:])+"\\n")\nsys.exit(%d)\n' % verify_rc)
        (self.integ / 'payload.txt').write_text('original')
        digest = subprocess.run(['sha256sum', 'payload.txt'], cwd=self.integ, capture_output=True, text=True, check=True).stdout
        for name in ('candidate', 'analysis', 'ingest_binary'):
            (self.integ / 'baseline' / (name + '.sha256')).write_text(digest)
        (self.integ / 'mode.json').write_text(json.dumps(modes or {}))
        self.record = self.root / 'return.txt'
        self.record.write_text('returned\n')

    def run(self, stage='i1', prefix='t1', runner=RUNNER, record=None):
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
            self.assertEqual(len(fake.lines('verify_calls.txt')[0].split()), len(want))

    def test_a_removed_required_test_cannot_complete_the_stage(self):
        for stage, drop in (('i1', ' fleet'), ('restart', ' i1r_repeat_armed_active')):
            folder = Path(tempfile.mkdtemp(prefix='g3g4-tool-'))
            text = RUNNER.read_text()
            self.assertEqual(text.count(drop + '"'), 1, drop)
            (folder / 'g3g4_run.sh').write_text(text.replace(drop + '"', '"'))
            (folder / 'g3g4_verify_run.py').write_text((EXP / 'tools/g3g4_verify_run.py').read_text())
            code, summary = Fake().run(stage, runner=folder / 'g3g4_run.sh')
            self.assertEqual(code, 49, summary)
            self.assertNotIn('STAGE_DONE', summary)

    def test_middle_failure_stops_and_never_counts_as_pass(self):
        cases = (('rc1', 40), ('rc139', 40), ('killed', 40), ('nofiles', 48), ('failcheck', 48), ('nochecks', 48), ('badsummary', 48),
                 ('wrongscen', 48), ('rawbad', 48), ('nomark', 48), ('crashlog', 46), ('consolecrash', 46))
        for stage, order in (('i1', I1), ('restart', RESTART)):
            for mode, want in cases:
                fake = Fake({order[2]: mode})
                code, summary = fake.run(stage)
                self.assertEqual((code, fake.called()), (want, order[:3]), (stage, mode, summary))
                self.assertNotIn('STAGE_DONE', summary)
                self.assertEqual(fake.lines('verify_calls.txt'), [])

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
