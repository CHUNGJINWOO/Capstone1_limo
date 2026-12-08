"""crash_judge·proc_watch의 판정 조건 점검(ROS 없음, 합성 기록, 커널·apport 읽기는 대역). 만든 폴더는 지우지 않는다."""
import json
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.dont_write_bytecode = True
sys.path.insert(0, str(HERE))
import crash_judge as cj                                                # noqa: E402

BASE = Path(tempfile.mkdtemp(prefix='judge_'))
results = []


def expect(name, got, want):
    results.append(got == want)
    print('%s %s got=%s want=%s' % ('PASS' if got == want else 'FAIL', name, got, want))


def build(case, *, edge_seen=1.0, edge_alive=1.0, central_seen=0.5, central_alive=0.5, kernel=False, signal=False, armed=False,
          nonzero_after=False, final_nonzero=False, designed=False, drop_watch=False, no_seen=False):
    run = BASE / case / 'runs' / ('p-ikill' if designed else 'p-normal')
    run.mkdir(parents=True)
    judged = time.time() - 100
    tear = judged + 2.0
    (run / 'result.json').write_text('{}')
    (run / 'resources.txt').write_text('x')
    os.utime(run / 'result.json', (judged, judged))
    os.utime(run / 'resources.txt', (tear, tear))
    rows = ['%.3f,%s,0' % (judged - 5 + i * 0.02, '0.1' if (final_nonzero and i == 200) or (nonzero_after and i == 300) else '0')
            for i in range(400)]
    (run / 'edge_out.csv').write_text('\n'.join(rows) + '\n')
    (run / 'driver_topics.jsonl').write_text(json.dumps({'t': judged - 0.5, 'topic': 'gate', 'data': {'armed': armed, 'arm_pending': False}}) + '\n')
    tb = 'Traceback (most recent call last):'
    (run / 'safety.log').write_text(tb + '\n  File x\nrclpy.executors.ExternalShutdownException\n')
    code = -11 if signal else 1
    died = "[ERROR] [python3-3]: process has died [pid 50, exit code %d, cmd '/usr/bin/python3 -s -B /x/central_local.py']." % code
    ingress = "[ERROR] [python3-1]: process has died [pid 41, exit code 3, cmd '/usr/bin/python3 -s -B /x/central_ingress.py']."
    (run / 'central.log').write_text(died + '\n' + (ingress + '\n' if designed else ''))
    seen = [] if no_seen else [{'file': 'safety.log', 't_seen': tear + edge_seen, 'text': tb},
                               {'file': 'central.log', 't_seen': judged + central_seen, 'text': died}]
    procs = [{'pid': 11, 'nspid': [11, 2], 'cmd': 'python3 /x/stall_detector_node.py', 'last_wall': tear + edge_alive},
             {'pid': 12, 'nspid': [12, 50], 'cmd': '/usr/bin/python3 -s -B /x/central_local.py python3', 'last_wall': judged + central_alive}]
    watch = run.parent / 'w.json'
    if not drop_watch:
        watch.write_text(json.dumps({'processes': procs, 'log_lines': seen, 'stopped_by_file': True}))
    cj.kernel_events = lambda s, e: ([{'source': 'kernel', 't': judged, 'host_pid': 11, 'name': 'x', 'text': 'segfault'}] if kernel else [])
    cj.apport_events = lambda s, e: []
    import contextlib
    import io
    with contextlib.redirect_stdout(io.StringIO()):
        return cj.main(run, judged - 60, judged + 30, watch)


expect('cleanup exceptions after boundary -> 11', build('ok'), 11)
expect('edge exception seen before teardown -> 13', build('e_early', edge_seen=-0.5), 13)
expect('edge process gone before teardown -> 13', build('e_dead', edge_alive=-1.5), 13)
expect('central exception seen before driver end -> 13', build('c_early', central_seen=-1.0), 13)
expect('central process gone before driver end -> 13', build('c_dead', central_alive=-1.5), 13)
expect('exception time never observed -> 13', build('noseen', no_seen=True), 13)
expect('kernel segfault -> 10', build('kern', kernel=True), 10)
expect('launch signal exit -> 10', build('sig', signal=True), 10)
expect('approval still armed at end -> 13', build('armed', armed=True), 13)
expect('nonzero wheel after judged -> 13', build('nzafter', nonzero_after=True), 13)
expect('nonzero wheel in last 2 s before judged -> 13', build('nzfinal', final_nonzero=True), 13)
expect('no process watch -> 12', build('nowatch', drop_watch=True), 12)
expect('designed ingress exit separated -> 11', build('designed', designed=True), 11)
# proc_watch: D5_RUN 프로세스의 NSpid·명령과 로그의 예외 줄 관측 시각
run = BASE / 'watch' / 'runs' / 'selftest-run'
run.mkdir(parents=True)
child = subprocess.Popen([sys.executable, '-c', 'import time,sys; time.sleep(0.6); open(sys.argv[1],"a").write("Traceback (most recent call last):\\nValueError: x\\n"); time.sleep(0.6)',
                          str(run / 'a.log')], env={**os.environ, 'D5_RUN': 'selftest-run'})
w = subprocess.Popen([sys.executable, '-I', '-B', str(HERE / 'proc_watch.py'), 'selftest-run', str(run), str(run / 'w.json'), str(run / 'stop')])
t0 = time.time()
child.wait()
time.sleep(0.2)
(run / 'stop').write_text('')
w.wait(timeout=20)
d = json.loads((run / 'w.json').read_text())
seen = [x for x in d['log_lines'] if x['file'] == 'a.log']
expect('watch records process with NSpid', bool([p for p in d['processes'] if p['pid'] == child.pid and p['nspid']]), True)
expect('watch stamps traceback line after it was written', bool(seen) and 0.5 <= seen[0]['t_seen'] - t0 <= 1.5, True)
print('TOTAL %d PASS %d dir %s' % (len(results), sum(results), BASE))
sys.exit(0 if all(results) else 1)
