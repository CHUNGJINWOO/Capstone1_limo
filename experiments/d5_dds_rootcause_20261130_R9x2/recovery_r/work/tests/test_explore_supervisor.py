"""탐색기 감독 프로세스(explore_supervisor.py)와 제어 파일(explore_ctl.py), 수명 정책 분류 시험. ROS 없음.

탐색기 대신 아무 일도 하지 않는 작은 Python 프로세스를 자식으로 쓴다. 따라서 여기서 확인하는 것은 '프로세스를 죽이고 같은 인자로
다시 띄우는 절차와 실패 시의 종료'까지다. 실제 탐색기의 내부 상태가 비는지, 게이트·Nav2와의 동작은 격리 ROS 시험의 몫이다.
"""
import hashlib
import json
import os
import signal
import stat
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'candidate/gate'))
sys.path.insert(0, str(ROOT / 'candidate/launch'))
import explore_ctl as ctl          # noqa: E402
import lifecycle_policy            # noqa: E402

SUP = str(ROOT / 'candidate/gate/explore_supervisor.py')
CHILD = 'import signal,sys,time\n%s\nopen(sys.argv[1],"a").write("start %%s\\n" %% " ".join(sys.argv[2:]))\nwhile True: time.sleep(0.05)\n'


def alive(pid):
    try:
        os.kill(pid, 0)
    except OSError:
        return False
    try:                                # 좀비(끝났지만 부모가 회수 전)는 살아 있는 것이 아니다
        with open('/proc/%d/stat' % pid) as f:
            return f.read().rsplit(')', 1)[1].split()[0] != 'Z'
    except OSError:
        return False


class SupervisorTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.d = self.tmp.name
        self.ctl = os.path.join(self.d, 'ctl')
        os.mkdir(self.ctl, 0o700)
        self.log = os.path.join(self.d, 'child.log')
        self.proc = None

    def tearDown(self):
        if self.proc is not None and self.proc.poll() is None:
            self.proc.kill()
            self.proc.wait(5)
        self.tmp.cleanup()

    def child_script(self, ignore_sigint=False, name='explore'):
        path = os.path.join(self.d, name)
        with open(path, 'w') as f:
            f.write('#!/usr/bin/env python3\n' + CHILD % ('signal.signal(signal.SIGINT, signal.SIG_IGN)' if ignore_sigint else ''))
        os.chmod(path, 0o755)
        return path

    def start(self, child, extra=(), args=('--ros-args', '-p', 'x:=1')):
        self.proc = subprocess.Popen([sys.executable, '-B', SUP, '--ctl-dir', self.ctl, *extra, '--', child, self.log, *args],
                                     stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        return self.wait_status(lambda s: s is not None and s['state'] == ctl.RUNNING)

    def wait_status(self, cond, timeout=6.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            s = ctl.read_status(self.ctl)
            if cond(s):
                return s
            if self.proc.poll() is not None:
                break
            time.sleep(0.02)
        self.fail('status condition not reached: %s rc=%s' % (ctl.read_status(self.ctl), self.proc.poll()))

    def starts(self, want=1):
        """자식이 남긴 시작 기록. 자식은 뜬 뒤 조금 있다가 쓰므로 want줄이 될 때까지 잠깐 기다린다(더 늘지 않는지는 호출자가 본다)."""
        end = time.monotonic() + 3.0
        lines = []
        while time.monotonic() < end:
            if os.path.exists(self.log):
                with open(self.log) as f:
                    lines = f.read().splitlines()
            if len(lines) >= want:
                break
            time.sleep(0.02)
        return lines

    # ---- 재시작 ----
    def test_restart_gives_new_pid_same_arguments(self):
        st = self.start(self.child_script())
        self.assertEqual(st['restarts'], 0)
        seq = ctl.request_restart(self.ctl, st, 'req-1')
        after = self.wait_status(lambda s: ctl.restarted(st, s, seq))
        self.assertNotEqual(after['pid'], st['pid'])
        self.assertFalse(alive(st['pid']))                       # 옛 탐색기 프로세스는 없어졌다(내부 상태도 함께)
        self.assertTrue(alive(after['pid']))
        self.assertEqual(after['restarts'], 1)
        self.assertEqual(after['instance'], st['instance'])
        self.assertIsNone(self.proc.poll())                      # 감독 프로세스는 계속 살아 있다(launch가 보는 프로세스)
        self.assertEqual(self.starts(2), ['start --ros-args -p x:=1'] * 2)       # 같은 인자로 두 번 시작

    def test_second_restart_and_status_freshness(self):
        st = self.start(self.child_script())
        seq = ctl.request_restart(self.ctl, st, 'req-1')
        s1 = self.wait_status(lambda s: ctl.restarted(st, s, seq))
        seq2 = ctl.request_restart(self.ctl, s1, 'req-2')
        s2 = self.wait_status(lambda s: ctl.restarted(s1, s, seq2))
        self.assertEqual(s2['restarts'], 2)
        self.assertIsNone(ctl.read_status(self.ctl, now_mono=time.monotonic() + 5.0))    # 오래된 상태는 믿지 않는다

    def test_child_ignoring_sigint_is_killed_and_restarted(self):
        st = self.start(self.child_script(ignore_sigint=True), extra=('--stop-timeout-s', '0.5'))
        seq = ctl.request_restart(self.ctl, st, 'req-1')
        after = self.wait_status(lambda s: ctl.restarted(st, s, seq), timeout=8.0)
        self.assertFalse(alive(st['pid']))
        self.assertTrue(alive(after['pid']))

    # ---- T18: 요청의 진위 ----
    def test_wrong_instance_and_wrong_seq_are_rejected(self):
        st = self.start(self.child_script())
        for bad in ({'instance': 'f' * 16, 'seq': st['last_seq'] + 1}, {'instance': st['instance'], 'seq': st['last_seq'] + 2},
                    {'instance': st['instance'], 'seq': 'x'}, ['not', 'a', 'dict']):
            ctl.write_json(os.path.join(self.ctl, ctl.REQUEST), bad)
            time.sleep(0.4)
            now = ctl.read_status(self.ctl)
            self.assertEqual((now['pid'], now['restarts'], now['last_seq']), (st['pid'], 0, st['last_seq']), bad)
        self.assertTrue(alive(st['pid']))
        self.assertTrue(ctl.read_status(self.ctl)['last_reject'].startswith('SEQ_NOT_NEXT'))
        # 처리한 요청을 다시 써도(재생) 두 번 재시작하지 않는다
        seq = ctl.request_restart(self.ctl, st, 'req-1')
        s1 = self.wait_status(lambda s: ctl.restarted(st, s, seq))
        ctl.write_json(os.path.join(self.ctl, ctl.REQUEST), {'instance': st['instance'], 'seq': seq})
        time.sleep(0.4)
        self.assertEqual(ctl.read_status(self.ctl)['pid'], s1['pid'])

    def test_stale_request_from_previous_run_is_removed(self):
        ctl.write_json(os.path.join(self.ctl, ctl.REQUEST), {'instance': 'a' * 16, 'seq': 1})
        st = self.start(self.child_script())
        time.sleep(0.4)
        self.assertEqual(ctl.read_status(self.ctl)['restarts'], 0)
        self.assertFalse(os.path.exists(os.path.join(self.ctl, ctl.REQUEST)))
        self.assertTrue(alive(st['pid']))

    # ---- T16: 재시작 실패 ----
    def test_sha256_checked_at_start_and_at_every_restart(self):
        child = self.child_script()
        good = hashlib.sha256(open(child, 'rb').read()).hexdigest()
        st = self.start(child, extra=('--exe', child, '--sha256', good))
        self.starts(1)
        with open(child, 'a') as f:                              # 실행 중에 파일이 바뀌었다
            f.write('# changed\n')
        seq = ctl.request_restart(self.ctl, st, 'req-1')
        self.assertEqual(self.proc.wait(8), 71)                  # 다시 띄우지 않고 끝난다 → launch가 주행 묶음을 닫는다
        self.assertFalse(alive(st['pid']))
        self.assertEqual(len(self.starts()), 1)
        self.assertEqual(seq, st['last_seq'] + 1)

    def test_sha256_mismatch_at_first_start(self):
        child = self.child_script()
        p = subprocess.run([sys.executable, '-B', SUP, '--ctl-dir', self.ctl, '--exe', child, '--sha256', '0' * 64, '--', child, self.log],
                           capture_output=True, text=True, timeout=10)
        self.assertEqual(p.returncode, 71)
        self.assertFalse(os.path.exists(self.log))

    def test_missing_executable_and_bad_usage_and_unsafe_dir(self):
        p = subprocess.run([sys.executable, '-B', SUP, '--ctl-dir', self.ctl, '--', '/nonexistent/explore'], capture_output=True, timeout=10)
        self.assertEqual(p.returncode, 73)
        p = subprocess.run([sys.executable, '-B', SUP, '--ctl-dir', self.ctl], capture_output=True, timeout=10)
        self.assertEqual(p.returncode, 2)
        os.chmod(self.ctl, 0o755)                                # 다른 계정이 들어올 수 있는 폴더
        p = subprocess.run([sys.executable, '-B', SUP, '--ctl-dir', self.ctl, '--', self.child_script(), self.log], capture_output=True, timeout=10)
        self.assertEqual(p.returncode, 72)
        self.assertEqual(ctl.dir_problem(self.ctl), 'CTL_DIR_UNSAFE')
        self.assertIsNone(ctl.read_status(self.ctl))
        self.assertEqual(ctl.dir_problem(self.ctl + '-none'), 'CTL_DIR_MISSING')

    # ---- T17: 수명 정책 불변 ----
    def test_child_death_outside_restart_ends_supervisor(self):
        st = self.start(self.child_script())
        self.starts(1)
        os.kill(st['pid'], signal.SIGKILL)
        self.assertNotEqual(self.proc.wait(5), 0)                # 감독도 끝난다 → 기존과 같이 주행 묶음 종료
        self.assertEqual(len(self.starts()), 1)                  # 스스로 다시 띄우지 않는다

    def test_supervisor_sigint_stops_child(self):
        st = self.start(self.child_script())
        self.proc.send_signal(signal.SIGINT)
        self.assertEqual(self.proc.wait(8), 0)
        self.assertFalse(alive(st['pid']))

    def test_supervisor_sigkill_kills_child(self):
        st = self.start(self.child_script())
        self.proc.kill()
        self.proc.wait(5)
        end = time.monotonic() + 3.0
        while alive(st['pid']) and time.monotonic() < end:
            time.sleep(0.02)
        self.assertFalse(alive(st['pid']))                       # 탐색기만 남지 않는다(PR_SET_PDEATHSIG)

    def test_child_is_own_process_group(self):
        st = self.start(self.child_script())
        self.assertEqual(os.getpgid(st['pid']), st['pid'])
        self.assertNotEqual(os.getpgid(st['pid']), os.getpgid(self.proc.pid))

    def test_lifecycle_policy_classifies_supervised_explorer_as_drive(self):
        sup = ['/usr/bin/python3', '-s', '-u', SUP, '--ctl-dir', '/run/x/explore_ctl']
        stock = sup + ['--', '/opt/ros/humble/lib/explore_lite/explore', '--ros-args', '-r', '__node:=explore_node']
        self.assertEqual(lifecycle_policy.classify(stock), 'drive')
        p1 = os.path.join(self.d, 'p1bin')
        open(p1, 'w').close()
        cmd = sup + ['--exe', p1, '--sha256', '0' * 64, '--', p1, '--ros-args']
        self.assertEqual(lifecycle_policy.classify(cmd, p1), 'drive')
        self.assertTrue(lifecycle_policy.should_stop_drive(lifecycle_policy.classify(stock)))


class CtlTest(unittest.TestCase):
    def test_restarted_requires_every_condition(self):
        before = {'instance': 'i', 'pid': 10, 'restarts': 0, 'last_seq': 0, 'state': ctl.RUNNING}
        good = {'instance': 'i', 'pid': 11, 'restarts': 1, 'last_seq': 1, 'state': ctl.RUNNING}
        self.assertTrue(ctl.restarted(before, good, 1))
        for over in ({'pid': 10}, {'restarts': 0}, {'restarts': 2}, {'last_seq': 0}, {'state': ctl.RESTARTING}, {'instance': 'j'},
                     {'pid': None}):
            self.assertFalse(ctl.restarted(before, {**good, **over}, 1), over)
        self.assertFalse(ctl.restarted(before, None, 1))


if __name__ == '__main__':
    unittest.main()
