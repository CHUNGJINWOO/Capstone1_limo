"""조건부 '나'안의 결함 주입 시험. **실제** 실행기(g3g4_run.sh, 원문 그대로)·프로세스 관측·충돌 판정·자원 확인·실행 근거 확인을 함께 돌린다.

대역: 시나리오 실행기(대신 이름만 같은 파이썬 프로세스를 띄워 원하는 시점에 고장을 낸다), 원자료 검증기, 커널·apport 기록 읽기
(전용 이름공간에는 기록이 없고 호스트에 실제 충돌을 만들지 않는다). ROS·가상망·Gazebo·제품 프로세스는 없다. 파일을 지우지 않는다.
**전용 이름공간에서만** 돌린다: D5_ISOLATED=1, unshare -rnmpf --mount-proc 안에서 tmpfs /tmp 와 **tmpfs /dev/shm**.
비교용: D5_JUDGE_PATH=<판정기 파일>이면 그 판정기로 같은 시험을 돌린다(시험 전용).
"""
import json
import os
import signal
import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_g3g4_run as R                                           # noqa: E402  대역 통합 사본 틀을 같이 쓴다

EXP = R.EXP
JUDGE = os.environ.get('D5_JUDGE_PATH') or str(EXP / 'tools/g3g4_crash_judge.py')
I1 = R.I1
# 이름 → 로그 파일. central_local.py만 그래프 프로세스(central.log, launch 형식)다.
EDGE = {'mock_edge.py': 'mock.log', 'stall_detector_node.py': 'safety.log', 'watchdog_distributed.py': 'watchdog.log',
        'edge_watchdog_relay.py': 'relay.log', 'edge_command_gate': 'gate.log', 'central_net.py': 'net.log', 'pcap_meta.py': 'pcap.log'}

CHILD = r'''
import os, signal, sys, time, traceback
ctl, central = sys.argv[1], sys.argv[2]
def say(text):
    if central == '-':
        print(text, file=sys.stderr, flush=True)
    else:
        with open(central, 'a') as f:
            f.write(''.join('[python3-1] %s\n' % l for l in text.splitlines()))
def boom():
    try:
        raise RuntimeError('injected')
    except RuntimeError:
        say(traceback.format_exc())
done, end = 0, time.time() + 90
while time.time() < end:
    lines = open(ctl).read().split('\n')[:-1] if os.path.exists(ctl) else []
    for cmd in lines[done:]:
        done += 1
        if cmd == 'exit0':
            sys.exit(0)
        if cmd == 'raise':                      # 예외를 남기고 종료값 1
            boom(); sys.exit(1)
        if cmd == 'thread':                     # 예외를 남기지만 살아남는다
            boom()
        if cmd == 'silent':                     # 아무 기록 없이 종료값 1
            os._exit(1)
        if cmd == 'sigkill':
            os.kill(os.getpid(), signal.SIGKILL)
    time.sleep(0.02)
'''

# 시나리오 실행기 대역. mode.json: {시나리오: {"during"|"between"|"cleanup": [[프로세스, 명령]], "os": [[프로세스|"unknown", 단계]], "extra": 이름}}
STUB = r'''
import json, os, subprocess, sys, time
from pathlib import Path
rid, scen = sys.argv[1], sys.argv[2]
plan = json.loads(Path('mode.json').read_text()).get(scen, {})
EDGE = json.loads(Path('edge.json').read_text())
with open('calls.txt', 'a') as f:
    f.write('%s %s\n' % (rid, scen))
run = Path('runs') / rid
run.mkdir(parents=True)
ctl = Path('ctl') / rid
ctl.mkdir(parents=True)
central = run / 'central.log'
env = dict(os.environ, D5_RUN=rid)
kids = {}
for name in list(EDGE) + ['central_local.py']:
    graph = name == 'central_local.py'
    extra = ["input_publisher_nodes:=['edge_command_gate']"] if name == 'watchdog_distributed.py' else []
    log = open(run / EDGE.get(name, 'central_child.out'), 'ab')
    kids[name] = subprocess.Popen([sys.executable, '-I', '-B', str(Path('fake') / name), str(ctl / name), str(central) if graph else '-'] + extra,
                                  env=env, stdin=subprocess.DEVNULL, stdout=log, stderr=log, start_new_session=True)
    log.close()
    Path('pids.txt').open('a').write('%d\n' % kids[name].pid)
with open(central, 'a') as f:
    f.write('[INFO] [python3-1]: process started with pid [%d]\n' % kids['central_local.py'].pid)
reported = set()

def report_graph_exit():
    p = kids['central_local.py']
    if p.poll() not in (None, 0) and 'g' not in reported:
        reported.add('g')
        with open(central, 'a') as f:
            f.write("[ERROR] [python3-1]: process has died [pid %d, exit code %d, cmd '/usr/bin/python3 central_local.py'].\n" % (p.pid, p.returncode))

def tell(name, cmd):
    with open(ctl / name, 'a') as f:
        f.write(cmd + '\n')

def phase(label):
    for name, cmd in plan.get(label, []):
        tell(name, cmd)
    for name, at in plan.get('os', []):                      # 커널 기록 대역
        if at == label:
            pid = kids[name].pid if name in kids else 999999
            Path('runs/%s.inject_os.json' % rid).write_text(json.dumps([{'source': 'kernel', 't': time.time(), 'host_pid': pid, 'text': 'segfault (injected record)'}]))
    time.sleep(0.5)
    report_graph_exit()

time.sleep(0.6)
phase('during')
extra = plan.get('extra', '')
if extra == 'kill_watch' or extra == 'corrupt_watch':
    if extra == 'corrupt_watch':
        Path('runs/%s.procwatch.json' % rid).write_text('not json')
    else:
        for pid in os.listdir('/proc'):
            if pid.isdigit():
                try:
                    cmd = Path('/proc/%s/cmdline' % pid).read_bytes().split(b'\0')
                except OSError:
                    continue
                if any(a.endswith(b'g3g4_proc_watch.py') for a in cmd) and rid.encode() in cmd and not any(a == b'timeout' for a in cmd[:1]):
                    os.kill(int(pid), 9)
(run / 'env.txt').write_text('run=%s scen=%s netem=none\n' % (rid, scen))
wanted = json.loads(Path('required.json').read_text())['required'].get(scen, {'a': 1})
checks = [{'name': n, 'status': 'PASS'} for n, k in sorted(wanted.items()) for _ in range(k)]
now = time.time()
t0 = now - 6.0
(run / 'edge_out.csv').write_text('\n'.join('%.3f,0,0' % (t0 + i * 0.02) for i in range(301)) + '\n')
(run / 'driver_topics.jsonl').write_text('\n'.join(json.dumps({'t': t0 + i * 0.2, 'topic': 'gate', 'data': {'armed': False}}) for i in range(-5, 40)) + '\n')
(run / 'raw_evidence.json').write_text(json.dumps({'status': 'OK'}))
(run / 'result.json').write_text(json.dumps({'scenario': scen, 'checks': checks, 'summary': {'PASS': len(checks), 'FAIL': 0}}))
time.sleep(0.1)
phase('between')
temp = str(Path('inject-temp-%s' % rid).resolve())          # 시험 사본마다 다른 경로(앞 시험의 흔적과 섞이지 않게)
if extra == 'temp_left':
    os.mkdir(temp)
if extra == 'shm_grew':
    Path('/dev/shm/fastrtps_inject_%s' % rid).write_text('x')
(run / 'tmp_paths.tsv').write_text('ipc\t%s\n' % temp)
(run / 'resources.txt').write_text('injected run\n')
time.sleep(0.5)
phase('cleanup')
left = {name for name, cmd in plan.get('cleanup', []) if cmd == 'stay'}
for name in kids:
    if name not in left:
        tell(name, 'exit0')
for name, p in kids.items():
    if name not in left:
        p.wait(timeout=20)
report_graph_exit()
(run.parent / (rid + '.console.log')).write_text('LEAK_CHECK=0 rc=0\nRAW_PRESERVE=OK\n')
sys.exit(0)
'''

WRAPPER = r'''
import importlib.util, json, sys
from pathlib import Path
spec = importlib.util.spec_from_loader('real_judge', importlib.machinery.SourceFileLoader('real_judge', @JUDGE@))
J = importlib.util.module_from_spec(spec)
spec.loader.exec_module(J)
J.__file__ = @HOME@                                   # 충돌 문구 목록(tests/vnet)을 찾는 기준
run = Path(sys.argv[1])
f = run.parent / (run.name + '.inject_os.json')
rows = json.loads(f.read_text()) if f.exists() else []
J.kernel_events = lambda s, e: rows
J.apport_events = lambda s, e: []
sys.exit(J.main(*sys.argv[1:5]))
'''


class Inject(R.Fake):
    def __init__(self, plan):
        super().__init__()
        (self.integ / 'analysis/stub.py').write_text(STUB)
        (self.integ / 'mode.json').write_text(json.dumps(plan))
        (self.integ / 'edge.json').write_text(json.dumps(EDGE))
        (self.integ / 'fake').mkdir()
        for name in list(EDGE) + ['central_local.py']:
            (self.integ / 'fake' / name).write_text(CHILD)
        # 도구는 원문 그대로. 커널·apport 읽기만 감싼다.
        (self.tools / 'g3g4_run.sh').write_text(R.RUNNER.read_text())
        for name in ('g3g4_proc_watch.py', 'g3g4_clean_check.py'):
            (self.tools / name).write_text((EXP / 'tools' / name).read_text())
        (self.tools / 'g3g4_crash_judge.py').write_text('import importlib.machinery\n' + WRAPPER.replace('@JUDGE@', repr(JUDGE))
                                                        .replace('@HOME@', repr(str(EXP / 'tools/g3g4_crash_judge.py'))))

    def stop_children(self):
        p = self.integ / 'pids.txt'
        for pid in (p.read_text().split() if p.exists() else []):
            try:
                cmd = Path('/proc/%s/cmdline' % pid).read_bytes()
                if str(self.integ).encode() in Path('/proc/%s/cwd' % pid).resolve().as_posix().encode() and b'fake/' in cmd:
                    os.kill(int(pid), signal.SIGKILL)
            except OSError:
                continue
        time.sleep(0.2)


class InjectTest(unittest.TestCase):
    def go(self, plan, stage='i1'):
        fake = Inject(plan)
        try:
            code, summary = fake.run(stage)
        finally:
            fake.stop_children()
        return fake, code, summary

    def stops(self, plan, want, mark=''):
        fake, code, summary = self.go({I1[0]: plan})
        self.assertEqual((code, fake.called()), (want, I1[:1]), summary)
        self.assertNotIn('STAGE_', summary.replace('START stage', ''))
        self.assertIn(mark, summary)

    # ---- 오탐 확인 ----
    def test_healthy_runs_pass_with_the_real_tools(self):
        fake, code, summary = self.go({})
        self.assertEqual((code, fake.called()), (0, I1), summary)
        self.assertEqual(summary.count('PASS\n'), len(I1), summary)
        self.assertEqual(summary.count('CLEAN_CHECK'), len(I1))

    # ---- 정리 단계: 그 실행 FAIL, 다음 시나리오 계속, 단계 FAIL ----
    def test_proven_cleanup_failures_continue_but_the_stage_fails(self):
        fake, code, summary = self.go({
            I1[0]: {'cleanup': [['central_local.py', 'raise']]},
            I1[1]: {'cleanup': [['stall_detector_node.py', 'raise']]},
            I1[2]: {'os': [['edge_command_gate', 'cleanup']]}})
        self.assertEqual((code, fake.called()), (43, I1), summary)
        self.assertEqual(summary.count('FAIL(cleanup-stage abnormal exit)'), 3, summary)
        self.assertIn('failed=3', summary)

    # ---- 즉시 중단 ----
    def test_edge_exception_during_the_run_stops(self):
        self.stops({'during': [['stall_detector_node.py', 'raise']]}, 45)

    def test_edge_exception_after_judgement_but_before_cleanup_stops(self):
        self.stops({'between': [['edge_watchdog_relay.py', 'raise']]}, 45)

    def test_central_thread_exception_during_the_run_stops_though_the_process_survives(self):
        self.stops({'during': [['central_local.py', 'thread']]}, 45)

    def test_central_exception_during_the_run_with_exit_only_at_cleanup_stops(self):
        self.stops({'during': [['central_local.py', 'thread']], 'cleanup': [['central_local.py', 'silent']]}, 45)

    def test_essential_process_gone_silently_during_the_run_stops(self):
        self.stops({'during': [['stall_detector_node.py', 'silent']]}, 45)

    def test_signal_crash_record_during_the_run_stops(self):
        self.stops({'during': [['edge_command_gate', 'sigkill']], 'os': [['edge_command_gate', 'during']]}, 46)

    def test_graph_process_killed_by_signal_during_the_run_stops(self):
        self.stops({'during': [['central_local.py', 'sigkill']]}, 46)

    def test_crash_record_that_cannot_be_attributed_stops(self):
        self.stops({'os': [['unknown', 'cleanup']]}, 46)

    def test_raw_recorder_failure_even_at_cleanup_stops(self):
        self.stops({'cleanup': [['pcap_meta.py', 'raise']]}, 45)

    def test_leftover_process_stops_before_the_next_run(self):
        self.stops({'cleanup': [['mock_edge.py', 'stay']]}, 28, 'RUN_PROCESS_ALIVE')

    def test_leftover_temporary_path_stops(self):
        self.stops({'extra': 'temp_left'}, 28, 'TEMP_LEFT')

    def test_shared_memory_growth_stops(self):
        self.stops({'extra': 'shm_grew'}, 28, 'SHM_GREW')

    def test_process_watch_killed_stops(self):
        self.stops({'extra': 'kill_watch'}, 44, 'NO_PROCESS_WATCH')

    def test_process_watch_result_unreadable_stops(self):
        self.stops({'extra': 'corrupt_watch'}, 44, 'NO_PROCESS_WATCH')


if __name__ == '__main__':
    if os.environ.get('D5_ISOLATED') != '1' or os.stat('/dev/shm').st_dev == os.stat('/dev').st_dev or os.listdir('/dev/shm'):
        sys.exit('전용 이름공간(D5_ISOLATED=1, 비어 있는 tmpfs /dev/shm)에서만 실행한다')
    unittest.main(verbosity=2)
