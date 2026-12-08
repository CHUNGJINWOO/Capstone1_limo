"""[V3d 2026-11-30] g3g4_proc_watch.py 결함 주입: pid 재사용. 전용 PID 이름공간(unshare -rnmpf)에서만 돌린다.
표식 없는 프로세스 P(pid N)를 관측기가 '다른 프로세스'로 본 뒤 죽이고, ns_last_pid로 같은 pid N을 이 실행의 프로세스 Q에 주어
관측기가 Q를 기록하는지 본다. 같은 시험을 수정 전 관측기(docs/before_c4)에 돌려 결함이 재현되는지도 확인한다(놓쳐야 한다).
실행: D5_ISOLATED=1 python3 -s -B tests/test_proc_watch_reuse.py"""
import json
import os
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
NEW = ROOT / 'tools/g3g4_proc_watch.py'
OLD = ROOT / 'tests/fixtures_v3d/g3g4_proc_watch_v3c.py'      # 수정 전(V3c) 관측기 사본 — 결함 재현 대조용
RID = 'reuse-test'


def scenario(watcher):
    d = Path(tempfile.mkdtemp(prefix='pwreuse-'))
    (d / 'run').mkdir()
    w = subprocess.Popen([sys.executable, '-I', '-B', str(watcher), RID, str(d / 'run'), str(d / 'out.json'), str(d / 'stop')])
    time.sleep(0.5)
    env = {k: v for k, v in os.environ.items() if k != 'D5_RUN'}
    p = subprocess.Popen(['sleep', '30'], env=env)                  # 표식 없음
    time.sleep(0.6)                                                 # 관측기가 '다른 프로세스'로 기억할 시간
    n = p.pid
    p.kill(); p.wait()
    with open('/proc/sys/kernel/ns_last_pid', 'w') as f:            # 다음 pid를 n으로(전용 PID 이름공간의 root만 가능)
        f.write(str(n - 1))
    q = subprocess.Popen(['bash', '-c', 'exec -a stall_detector_node.py sleep 2'], env=dict(env, D5_RUN=RID))
    reused = q.pid == n
    time.sleep(1.0)
    q.wait()
    (d / 'stop').write_text('')
    w.wait(10)
    procs = json.loads((d / 'out.json').read_text())['processes']
    seen = [x for x in procs if x['pid'] == n and 'stall_detector_node.py' in x['cmd']]
    return reused, bool(seen)


@unittest.skipUnless(os.environ.get('D5_ISOLATED') == '1', '전용 PID 이름공간에서만')
class Reuse(unittest.TestCase):
    def test_new_watcher_sees_process_on_reused_pid(self):
        reused, seen = scenario(NEW)
        self.assertTrue(reused, 'pid 재사용을 만들지 못했다(시험 장치 결함)')
        self.assertTrue(seen)

    def test_old_watcher_reproduces_the_miss(self):
        reused, seen = scenario(OLD)
        self.assertTrue(reused, 'pid 재사용을 만들지 못했다(시험 장치 결함)')
        self.assertFalse(seen)                                      # k10a-normal과 같은 놓침


if __name__ == '__main__':
    unittest.main(verbosity=2)
