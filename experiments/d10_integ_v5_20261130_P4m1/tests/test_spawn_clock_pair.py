"""4C 실행기(spawn_clock_pair.py)와 DDS 판본 확인(clock_runtime_check.py) 시험. ROS 통신 없음.

수신부·central_net 대신 작은 파이썬 대역 두 개를 띄워 통로의 보유자, 종료 전파, 시작 거부를 확인한다. 시험 파일은 TMPDIR 아래
mkdtemp 폴더에 만들고 지우지 않는다. 시험이 끝나면 이 시험이 띄운 프로세스가 남지 않았는지 본다.
실행 전제: ROS 환경이 source돼 있어야 한다(실행기의 실제 판본 확인을 그대로 통과시키기 위해).
"""
import json
import os
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
EDGE = ROOT / 'candidate/edge_link'
sys.path.insert(0, str(EDGE))
import clock_runtime_check as rc                                # noqa: E402
import spawn_clock_pair                                         # noqa: E402

LAUNCHER = str(EDGE / 'spawn_clock_pair.py')

# 대역 자식: 자기 통로 기술자의 inode와 열린 소켓 목록, 환경을 적고, MODE에 따라 행동한다.
FAKE = r'''#!/usr/bin/env python3
import json, os, signal, socket, subprocess, sys, time
sys.path[:0] = [%(edge)r, %(clock)r]
role = os.environ['FAKE_ROLE'] if os.path.basename(sys.argv[0]) != 'ingest' else 'ingest'
out = os.environ['FAKE_DIR']
if role == 'ingest':                                         # 수신부 구현의 인자 형식: --fd=N --clock-qos=…
    fd = int(sys.argv[1][len('--fd='):])
    assert sys.argv[1].startswith('--fd=')
else:
    fd = int(sys.argv[sys.argv.index('--clock-frame-fd') + 1])
def sockets():
    found = []
    for name in os.listdir('/proc/self/fd'):
        try:
            target = os.readlink('/proc/self/fd/' + name)
        except OSError:
            continue
        if target.startswith('socket:'):
            found.append(target)
    return found
inode = os.readlink('/proc/self/fd/%%d' %% fd)
mode = os.environ.get('FAKE_%%s' %% role.upper(), 'run')
child = None
if role == 'net':
    import clock_channel
    sock = clock_channel.adopt_socket(fd)
    # chronyc 질의 같은 자식에 통로가 넘어가지 않는지: close_fds를 끄고도 없어야 한다.
    child = subprocess.run(['python3', '-I', '-c',
        'import os\nfor n in os.listdir("/proc/self/fd"):\n  try: print(os.readlink("/proc/self/fd/"+n))\n  except OSError: pass'],
        capture_output=True, text=True, close_fds=False).stdout.split()
with open(out + '/' + role + '.tmp', 'w') as f:
    json.dump({'pid': os.getpid(), 'argv': sys.argv[1:], 'inode': inode, 'sockets': sockets(), 'child': child,
               'marker': os.environ.get('FAKE_MARK'), 'wrapped': os.environ.get('FAKE_WRAPPED')}, f)
os.replace(out + '/' + role + '.tmp', out + '/' + role + '.json')
if mode == 'ignore_int':
    signal.signal(signal.SIGINT, signal.SIG_IGN)
if mode.startswith('exit:'):
    time.sleep(0.3); sys.exit(int(mode.split(':')[1]))
if role == 'ingest':
    s = socket.socket(fileno=fd)
    s.sendall(b'hello')
    while True:
        time.sleep(0.05)
else:
    got = b''
    sock.setblocking(True)
    while True:
        data = sock.recv(100)
        if not data:
            open(out + '/net_eof', 'w').write(got.decode())
            if mode == 'linger':
                time.sleep(60)
            sys.exit(0)
        got += data
        open(out + '/net_rx', 'w').write(got.decode())
'''


def alive(pid):
    try:
        with open('/proc/%d/status' % pid) as f:
            return 'State:\tZ' not in f.read()
    except OSError:
        return False


class PairTest(unittest.TestCase):
    def setUp(self):
        self.dir = Path(tempfile.mkdtemp(prefix='t4c-pair-'))
        code = FAKE % {'edge': str(EDGE), 'clock': str(ROOT / 'candidate/clock_sync')}
        for name in ('ingest', 'net'):
            p = self.dir / name
            p.write_text(code)
            p.chmod(0o755)
        self.procs, self.pids = [], []

    def tearDown(self):
        for p in self.procs:
            if p.poll() is None:
                p.kill()
                p.wait(5)
        left = [pid for pid in self.pids if alive(pid)]
        for pid in left:
            os.kill(pid, signal.SIGKILL)
        self.assertEqual(left, [], '실행기가 끝난 뒤 자식이 남았다')

    def test_ingest_arguments_match_the_node(self):
        p = self.start(extra=('--ingest-arg=--clock-qos=best_effort',))
        ingest, _ = self.children()
        self.assertEqual(len(ingest['argv']), 2)
        self.assertRegex(ingest['argv'][0], r'^--fd=[0-9]+$')
        self.assertEqual(ingest['argv'][1], '--clock-qos=best_effort')
        source = (ROOT / 'clock_ingest/src/clock_ingest_node.cpp').read_text()
        self.assertIn('rfind("--fd=", 0)', source)
        self.assertIn('--clock-qos=best_effort', source)
        p.send_signal(signal.SIGINT)
        p.wait(10)

    def start(self, env=None, extra=(), grace='0.3', ingest=None):
        e = {**os.environ, 'FAKE_DIR': str(self.dir), 'FAKE_ROLE': 'net', 'PYTHONDONTWRITEBYTECODE': '1', **(env or {})}
        cmd = ['python3', '-s', '-B', LAUNCHER, '--ingest', ingest or str(self.dir / 'ingest'), '--grace-s', grace,
               '--net-pid-file', str(self.dir / 'net.pid'), '--ingest-pid-file', str(self.dir / 'ingest.pid'), *extra, '--',
               str(self.dir / 'net'), '--other', 'x']
        p = subprocess.Popen(cmd, env=e, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self.procs.append(p)
        return p

    def wait_for(self, name, seconds=8.0):
        path, end = self.dir / name, time.monotonic() + seconds
        while time.monotonic() < end:
            if path.exists() and path.read_text():
                return path.read_text()
            time.sleep(0.02)
        self.fail('missing ' + name)

    def children(self):
        ingest, net = (json.loads(self.wait_for(n + '.json')) for n in ('ingest', 'net'))
        self.pids += [ingest['pid'], net['pid']]
        return ingest, net

    def gone(self, pid, seconds=4.0):
        end = time.monotonic() + seconds
        while time.monotonic() < end and alive(pid):
            time.sleep(0.02)
        return not alive(pid)

    def test_only_the_two_children_hold_the_channel(self):
        p = self.start()
        ingest, net = self.children()
        self.assertEqual(self.wait_for('net_rx'), 'hello')
        self.assertNotEqual(ingest['inode'], net['inode'])
        self.assertNotIn(net['inode'], ingest['sockets'])
        self.assertNotIn(ingest['inode'], net['sockets'])
        self.assertFalse({net['inode'], ingest['inode']} & set(net['child']), 'central_net의 자식이 통로를 물려받았다')
        held = {}
        for pid in (p.pid, ingest['pid'], net['pid']):
            names = os.listdir('/proc/%d/fd' % pid)
            held[pid] = {os.readlink('/proc/%d/fd/%s' % (pid, n)) for n in names if os.path.exists('/proc/%d/fd/%s' % (pid, n))}
        ends = {ingest['inode'], net['inode']}
        self.assertFalse(held[p.pid] & ends, '실행기가 통로를 갖고 있다')
        self.assertEqual((held[ingest['pid']] & ends, held[net['pid']] & ends), ({ingest['inode']}, {net['inode']}))
        numbers = {x[len('socket:['):-1] for x in ends}
        with open('/proc/net/unix') as f:
            rows = [line.split() for line in f.read().splitlines()[1:]]
        mine = [r for r in rows if r[6] in numbers]
        self.assertEqual((len(mine), [r[7:] for r in mine]), (2, [[], []]), '통로에 경로가 있다')
        with self.assertRaises(OSError):                          # 같은 사용자의 다른 프로세스가 /proc 경로로 열 수 없다
            os.open('/proc/%d/fd/%s' % (net['pid'], net['argv'][net['argv'].index('--clock-frame-fd') + 1]), os.O_RDWR)
        self.assertEqual(net['argv'][:2], ['--other', 'x'])
        self.assertEqual((self.dir / 'net.pid').read_text().strip(), str(net['pid']))
        self.assertEqual((self.dir / 'ingest.pid').read_text().strip(), str(ingest['pid']))
        p.send_signal(signal.SIGINT)
        self.assertEqual(p.wait(10), 0, p.stdout.read())
        self.assertTrue(self.gone(ingest['pid']) and self.gone(net['pid']))

    def test_ingest_killed_net_sees_eof_then_is_closed(self):
        p = self.start(env={'FAKE_NET': 'linger'})
        ingest, net = self.children()
        self.wait_for('net_rx')
        t = time.monotonic()
        os.kill(ingest['pid'], signal.SIGKILL)
        self.assertEqual(self.wait_for('net_eof'), 'hello')       # 통로 끝을 실행기가 갖지 않으므로 EOF가 보인다
        eof_s = time.monotonic() - t
        self.assertEqual(p.wait(10), spawn_clock_pair.EXIT_INGEST_ENDED)
        self.assertTrue(self.gone(net['pid']))
        self.assertLess(eof_s, 0.6)

    def test_net_exit_stops_ingest_and_returns_its_code(self):
        for mode, code in (('exit:3', 3), ('exit:0', 0)):
            for n in ('ingest.json', 'net.json'):
                if (self.dir / n).exists():
                    os.replace(self.dir / n, self.dir / (n + '.%d' % code))
            p = self.start(env={'FAKE_NET': mode})
            ingest, _ = self.children()
            self.assertEqual(p.wait(10), code)
            self.assertTrue(self.gone(ingest['pid']))

    def test_net_killed_stops_ingest(self):
        p = self.start()
        ingest, net = self.children()
        os.kill(net['pid'], signal.SIGKILL)
        self.assertEqual(p.wait(10), 137)
        self.assertTrue(self.gone(ingest['pid']))

    def test_stubborn_child_is_killed(self):
        p = self.start(env={'FAKE_INGEST': 'ignore_int'})
        ingest, _ = self.children()
        p.send_signal(signal.SIGTERM)
        p.wait(10)
        self.assertTrue(self.gone(ingest['pid']))

    def test_children_die_with_the_launcher(self):
        p = self.start(env={'FAKE_INGEST': 'ignore_int', 'FAKE_NET': 'linger'})
        ingest, net = self.children()
        p.kill()
        p.wait(5)
        self.assertTrue(self.gone(ingest['pid']) and self.gone(net['pid']))

    def test_ingest_env_and_wrapper(self):
        wrap = self.dir / 'wrap.sh'
        wrap.write_text('#!/usr/bin/env bash\nexport FAKE_WRAPPED="${FAKE_MARK:-none}"\nexec "$@"\n')
        wrap.chmod(0o755)
        p = self.start(extra=('--ingest-env', 'FAKE_MARK=only-ingest', '--wrap', str(wrap)))
        ingest, net = self.children()
        self.assertEqual((ingest['marker'], ingest['wrapped'], net['marker'], net['wrapped']), ('only-ingest', 'only-ingest', None, 'none'))
        p.send_signal(signal.SIGINT)
        p.wait(10)

    def test_refusals_start_nothing(self):
        cases = (dict(env={'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp'}), dict(ingest=str(self.dir / 'absent')),
                 dict(extra=('--ingest-env', 'RMW_IMPLEMENTATION=rmw_cyclonedds_cpp')), dict(grace='9'),
                 dict(extra=('--ingest-env', 'NOEQUALS')))
        for case in cases:
            p = self.start(**case)
            self.assertEqual(p.wait(10), 78, (case, p.stdout.read()))
        time.sleep(0.5)
        self.assertFalse((self.dir / 'ingest.json').exists() or (self.dir / 'net.json').exists())


class ParentDeathTest(unittest.TestCase):
    def test_child_refuses_to_start_if_parent_already_changed(self):
        """prctl 설정 직후 부모가 기대와 다르면(fork 사이에 실행기가 죽은 경우) 자식을 실행하지 않는다."""
        marker = Path(tempfile.mkdtemp(prefix='t4c-pdeath-')) / 'ran'
        with self.assertRaises(subprocess.SubprocessError):
            subprocess.Popen(['touch', str(marker)], preexec_fn=spawn_clock_pair.die_with_parent(os.getpid() + 10_000_000))
        self.assertFalse(marker.exists())
        p = subprocess.Popen(['touch', str(marker)], preexec_fn=spawn_clock_pair.die_with_parent(os.getpid()))
        self.assertEqual(p.wait(10), 0)
        self.assertTrue(marker.exists())

    def test_relay_uses_the_same_rule(self):
        sys.path.insert(0, str(ROOT / 'tests/vnet'))
        import clock_frame_relay
        with self.assertRaises(subprocess.SubprocessError):
            subprocess.Popen(['true'], preexec_fn=clock_frame_relay.die_with_parent(os.getpid() + 10_000_000))


class RuntimeCheckTest(unittest.TestCase):
    def prefix(self, rmw='6.2.11', shared='6.2.11', fastrtps='2.6.12'):
        d = Path(tempfile.mkdtemp(prefix='t4c-prefix-'))
        for name, version in (('rmw_fastrtps_cpp', rmw), ('rmw_fastrtps_shared_cpp', shared)):
            (d / 'share' / name).mkdir(parents=True)
            (d / 'share' / name / 'package.xml').write_text('<package><name>%s</name><version>%s</version></package>' % (name, version))
        (d / 'include/fastrtps/fastrtps').mkdir(parents=True)
        (d / 'include/fastrtps/fastrtps/config.h').write_text('#define FASTRTPS_VERSION_STR "%s"\n' % fastrtps)
        return str(d)

    def test_install_versions(self):
        good = self.prefix()
        self.assertIsNone(rc.install_problem({'AMENT_PREFIX_PATH': good}))
        self.assertIsNone(rc.install_problem({'AMENT_PREFIX_PATH': good, 'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp'}))
        for kw in (dict(rmw='6.2.12'), dict(shared='6.3.0'), dict(fastrtps='2.6.11')):
            self.assertIn('NOT_VERIFIED', rc.install_problem({'AMENT_PREFIX_PATH': self.prefix(**kw)}), kw)
        # 앞 overlay의 다른 판본이 뒤의 확인된 설치본을 가린다
        self.assertIn('NOT_VERIFIED', rc.install_problem({'AMENT_PREFIX_PATH': self.prefix(rmw='9.9.9') + ':' + good}))
        self.assertEqual(rc.install_problem({}), 'AMENT_PREFIX_PATH_EMPTY')
        self.assertIn('MISSING', rc.install_problem({'AMENT_PREFIX_PATH': '/nonexistent'}))
        self.assertIn('RMW_NOT_VERIFIED', rc.install_problem({'AMENT_PREFIX_PATH': good, 'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp'}))

    def test_this_machine(self):
        self.assertIsNone(rc.install_problem(), '이 PC의 설치본이 확인 목록과 다르다')

    def test_loaded_library(self):
        row = '7f0 r-xp 0 08:02 1 /opt/ros/humble/lib/%s\n'
        self.assertIsNone(rc.loaded_problem('rmw_fastrtps_cpp', row % 'libfastrtps.so.2.6.12' * 3))
        self.assertIn('RMW_NOT_VERIFIED', rc.loaded_problem('rmw_cyclonedds_cpp', row % 'libfastrtps.so.2.6.12'))
        self.assertEqual(rc.loaded_problem('rmw_fastrtps_cpp', row % 'libc.so.6'), 'FASTRTPS_NOT_LOADED')
        self.assertIn('LOADED_NOT_VERIFIED', rc.loaded_problem('rmw_fastrtps_cpp',
                                                             row % 'libfastrtps.so.2.6.12' + row % 'libfastrtps.so.2.14.0'))

    def test_monotonic_clock(self):
        self.assertIsNone(rc.monotonic_problem())
        self.assertIn('MONOTONIC', rc.monotonic_problem('QueryPerformanceCounter()'))


if __name__ == '__main__':
    unittest.main(verbosity=2)
