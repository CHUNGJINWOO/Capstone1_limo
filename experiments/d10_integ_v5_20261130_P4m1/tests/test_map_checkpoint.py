"""지도 체크포인트 A안 단위 시험(ROS 그래프·DDS·Gazebo 없음).

실행(저장소 루트, ROS Humble source 뒤):
  python3 -s -B experiments/d6_map_ckpt_20261129_P2c7/tests/test_map_checkpoint.py
ROS source가 필요한 부분은 import뿐이다(기존 RosSaver의 slam_toolbox 형·ament 패키지 위치, launch 해석). 노드는 만들지 않는다.
검증 수준: unit·static. 실제 slam_toolbox 직렬화·map_saver_cli·Gazebo에서의 동작은 확인하지 않는다.

가짜 저장기(FakeSaver)는 map_saver_cli와 같은 trinary 규칙으로 PGM·YAML을, boost 머리표를 가진 pose graph 파일을 만든다.
"""
import ast
import errno
import hashlib
import importlib.util
import json
import os
import shutil
import signal
import stat
import subprocess
import sys
import tempfile
import textwrap
import threading
import time
import unittest
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
EXP = HERE.parent
CAND = EXP / 'candidate'
BASE = EXP.parent / 'd5_integ_v2_20261129_M6c4' / 'candidate'      # 패치 기준(읽기만)
AGENT = CAND / 'fleet_control' / 'agent' / 'limo_robot_agent'
TMPROOT = os.environ.get('CKPT_TMP') or None
sys.path[:0] = [str(CAND / 'central'), str(AGENT)]

import map_checkpoint_core as core                                   # noqa: E402
from limo_robot_agent.local_process import write_json                # noqa: E402  (기존 원자적 JSON 쓰기)

SESSION = 'c0ffee' * 5


def tmpdir(prefix):
    return Path(tempfile.mkdtemp(prefix=prefix, dir=TMPROOT))


def make_grid(w=40, h=30, seed=0, stamp=1):
    a = np.full((h, w), -1, dtype=np.int8)
    a[2:h - 2, 2:w - 2] = 0
    a[2, 2:w - 2] = 100
    a[5 + seed % (h - 10), 5] = 100                                  # seed로 버전 구분
    return core.Grid(w, h, 0.05, (-1.0, -0.75, 0.0), 'map', stamp, a.tobytes(), time.monotonic())


def write_map(directory: Path, grid, free='0.196', image='map.pgm', flip=True, cut=0, name='map'):
    c = grid.classes()
    img = np.where(c == -1, 205, np.where(c == 0, 254, 0)).astype(np.uint8)
    if flip:
        img = np.flipud(img)
    body = img.tobytes()
    if cut:
        body = body[:-cut]
    (directory / (name + '.pgm')).write_bytes(b'P5\n# CREATOR: test\n%d %d\n255\n' % (grid.width, grid.height) + body)
    (directory / (name + '.yaml')).write_text(
        'image: %s\nmode: trinary\nresolution: %s\norigin: [%s, %s, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: %s\n'
        % (image, grid.resolution, grid.origin[0], grid.origin[1], free))


def write_graph(directory: Path, size=5000, magic=True):
    for ext in ('posegraph', 'data'):
        (directory / ('graph.' + ext)).write_bytes((core.BOOST_MAGIC if magic else b'X' * 30) + os.urandom(size))


class FakeSaver:
    """RosSaver 인터페이스 대역. 옵션으로 고장을 만든다."""

    def __init__(self, history):
        self.history = history
        self.free = core.FREE_THRESH
        self.raster_mode = 'ok'
        self.graph_mode = 'ok'
        self.graph_delay = 0.0
        self.during_graph = None
        self.pose = (0.5, 0.25, 0.1)
        self.ready_value = (True, '')
        self.calls = []

    def ready(self):
        return self.ready_value

    def sample(self):
        return {'t': time.time(), 'x': self.pose[0], 'y': self.pose[1], 'yaw': self.pose[2]} if self.pose else {'t': time.time()}

    def save_raster(self, directory):
        t0 = time.time()
        self.calls.append('raster')
        if self.raster_mode == 'fail':
            return {'ok': False, 'started': t0, 'finished': time.time(), 'error': 'map_saver_cli exited with an error'}
        if self.raster_mode == 'enospc':
            raise OSError(errno.ENOSPC, 'No space left on device')
        g = self.history.latest()
        if self.raster_mode == 'stale':
            g = make_grid(seed=7)                                    # 관측한 적 없는 지도
        write_map(directory, g, free='0.25' if self.raster_mode == 'free025' else '0.196',
                  image='other.pgm' if self.raster_mode == 'image' else 'map.pgm',
                  cut=5 if self.raster_mode == 'truncated' else 0)
        return {'ok': True, 'started': t0, 'finished': time.time(), 'error': ''}

    def save_posegraph(self, directory):
        t0 = time.time()
        self.calls.append('graph')
        time.sleep(self.graph_delay)
        if self.during_graph:
            self.during_graph()
        if self.graph_mode == 'fail':
            return {'ok': False, 'started': t0, 'finished': time.time(), 'result_code': 255, 'error': 'serialize_map returned result 255'}
        if self.graph_mode == 'enospc':
            (directory / 'graph.posegraph').write_bytes(core.BOOST_MAGIC[:10])
            raise OSError(errno.ENOSPC, 'No space left on device')
        write_graph(directory, magic=self.graph_mode != 'badmagic')
        if self.graph_mode == 'missingdata':
            (directory / 'graph.data').unlink()
        if self.graph_mode == 'empty':
            (directory / 'graph.data').write_bytes(b'')
        return {'ok': True, 'started': t0, 'finished': time.time(), 'result_code': 0, 'error': ''}


class _Base(unittest.TestCase):
    def setUp(self):
        self.root = tmpdir('ckpt_')
        self.store = core.CheckpointStore(self.root, write_json)
        self.history = core.GridHistory()
        self.history.add(make_grid(seed=0))
        self.saver = FakeSaver(self.history)
        self.ctx = {'central_session': SESSION, 'mapping': 'RUNNING', 'map_id': 'slam-' + SESSION[:12], 'map_version': 'live',
                    'content_hash': 'abc', 'edge_boot_id': '7'}
        self.scheduler = core.Scheduler(30.0)
        self.logs = []
        self.cp = core.Checkpointer(self.store, self.saver, self.history, lambda: dict(self.ctx), self.scheduler,
                                    min_free_bytes=1024, log=self.logs.append)

    def good(self):
        r = self.cp.run_once('PERIODIC')
        self.assertEqual(r['status'], 'CONFIRMED', r)
        return Path(r['dir'])

    def assert_previous_preserved(self, previous, result, code=None):
        self.assertEqual(result['status'], 'FAILED', result)
        if code:
            self.assertEqual(result['code'], code, result)
        path, _ = self.store.latest_valid()
        self.assertEqual(path, previous)
        core.CheckpointStore.verify(previous)
        self.assertEqual(json.loads((self.root / 'LATEST.json').read_text())['dir'], str(previous))
        staging = Path(result['dir'])
        self.assertTrue(staging.name.endswith('.staging') and staging.is_dir(), '실패본은 지우지 않고 staging으로 남긴다')
        self.assertEqual(json.loads((staging / 'status.json').read_text())['status'], 'FAILED')


class ConfirmTest(_Base):
    def test_confirmed_files_and_manifest(self):
        final = self.good()
        self.assertEqual(final.name, 'ckpt_000001')
        self.assertEqual(sorted(p.name for p in final.iterdir()),
                         ['graph.data', 'graph.posegraph', 'manifest.json', 'map.pgm', 'map.yaml'])
        m = json.loads((final / 'manifest.json').read_text())
        self.assertEqual(m['schema'], core.SCHEMA)
        self.assertEqual(m['session']['central_session'], SESSION)
        self.assertEqual(m['frame']['frame_id'], 'map')
        self.assertEqual((m['frame']['width'], m['frame']['height'], m['frame']['resolution']), (40, 30, 0.05))
        self.assertGreaterEqual(m['times']['finished_wall'], m['times']['started_wall'])
        for key, name in core.FILES.items():
            self.assertEqual(m['files'][key]['sha256'], hashlib.sha256((final / name).read_bytes()).hexdigest())
        self.assertEqual(m['integrity']['raster_matches_map_digest'], self.history.latest().digest)
        self.assertEqual(m['consistency']['level'], 'CONSISTENT')
        self.assertIn('NO_AUTO_RESTORE', m['restore_policy'])
        self.assertEqual(json.loads((self.root / 'LATEST_CONSISTENT.json').read_text())['dir'], str(final))
        self.assertEqual(self.scheduler.last_confirmed_grid, self.history.latest().digest)

    def test_numbers_never_reused(self):
        a, b = self.good(), self.good()
        self.saver.graph_mode = 'fail'
        c = self.cp.run_once('PERIODIC')
        self.saver.graph_mode = 'ok'
        d = self.good()
        self.assertEqual([a.name, b.name, Path(c['dir']).name, d.name],
                         ['ckpt_000001', 'ckpt_000002', 'ckpt_000003.staging', 'ckpt_000004'])

    def test_sessions_are_separate(self):
        a = self.good()
        self.ctx['central_session'] = 'newsession1'
        b = self.good()
        self.assertEqual(b.parent.name, 'newsession1')
        self.assertEqual(self.store.latest_valid(SESSION)[0], a)
        self.assertEqual(self.store.latest_valid()[0], b)

    def test_bad_session_name_rejected(self):
        self.ctx['central_session'] = '../escape'
        r = self.cp.run_once('PERIODIC')
        self.assertEqual((r['status'], r['code']), ('FAILED', 'BAD_SESSION'))
        self.assertFalse((self.root.parent / 'escape').exists())


class FailureKeepsPreviousTest(_Base):
    def test_every_failure_mode(self):
        previous = self.good()
        cases = [('raster', 'fail', 'RASTER_FAILED'), ('raster', 'truncated', 'PGM_INVALID'), ('raster', 'stale', 'RASTER_MISMATCH'),
                 ('raster', 'free025', 'YAML_INVALID'), ('raster', 'image', 'YAML_INVALID'), ('raster', 'enospc', 'DISK_FULL'),
                 ('graph', 'fail', 'POSEGRAPH_FAILED'), ('graph', 'badmagic', 'POSEGRAPH_INVALID'),
                 ('graph', 'missingdata', 'POSEGRAPH_MISSING'), ('graph', 'empty', 'POSEGRAPH_INVALID'), ('graph', 'enospc', 'DISK_FULL')]
        for kind, mode, code in cases:
            with self.subTest(kind=kind, mode=mode):
                self.saver.raster_mode, self.saver.graph_mode = ('ok', 'ok')
                setattr(self.saver, kind + '_mode', mode)
                self.assert_previous_preserved(previous, self.cp.run_once('PERIODIC'), code)

    def test_session_change_during_save(self):
        previous = self.good()
        self.saver.during_graph = lambda: self.ctx.update(central_session='otherSession')
        self.assert_previous_preserved(previous, self.cp.run_once('PERIODIC'), 'SESSION_CHANGED')

    def test_unflipped_image_is_rejected(self):
        previous = self.good()
        orig = self.saver.save_raster

        def upside_down(d):
            write_map(d, self.history.latest(), flip=False)
            return {'ok': True, 'started': 0, 'finished': 0}

        self.saver.save_raster = upside_down
        self.assert_previous_preserved(previous, self.cp.run_once('PERIODIC'), 'RASTER_MISMATCH')
        self.saver.save_raster = orig

    def test_low_disk_creates_nothing(self):
        previous = self.good()
        before = sorted(p.name for p in previous.parent.iterdir())
        self.store.free_bytes = lambda: 10
        r = self.cp.run_once('PERIODIC')
        self.assertEqual((r['status'], r['code']), ('SKIPPED', 'LOW_DISK'))
        self.assertEqual(sorted(p.name for p in previous.parent.iterdir()), before)
        self.assertEqual(self.saver.calls.count('raster'), 1)

    def test_low_disk_uses_three_times_last_size(self):
        self.good()
        size = self.cp.last_size
        self.store.free_bytes = lambda: 3 * size - 1
        self.assertEqual(self.cp.run_once('PERIODIC')['code'], 'LOW_DISK')
        self.store.free_bytes = lambda: 3 * size + 1
        self.assertEqual(self.cp.run_once('PERIODIC')['status'], 'CONFIRMED')

    def test_saver_not_ready_and_no_map(self):
        self.saver.ready_value = (False, 'slam_toolbox serialize_map service is not available')
        self.assertEqual(self.cp.run_once('PERIODIC')['code'], 'SAVER_NOT_READY')
        self.saver.ready_value = (True, '')
        self.cp.history = core.GridHistory()
        self.assertEqual(self.cp.run_once('PERIODIC')['code'], 'NO_MAP')
        self.assertEqual([p for p in self.root.iterdir() if p.is_dir()], [])

    def test_pointer_write_failure_still_findable(self):
        calls = {'n': 0}

        def flaky(path, value):
            if path.name.startswith('LATEST'):
                raise OSError(errno.ENOSPC, 'No space left on device')
            write_json(path, value)

        self.store.write_json = flaky
        final = self.good()
        self.assertFalse((self.root / 'LATEST.json').exists())
        self.assertEqual(self.store.latest_valid()[0], final)

    def test_manifest_write_failure_not_confirmed(self):
        previous = self.good()

        def flaky(path, value):
            if path.name == 'manifest.json':
                raise OSError(errno.ENOSPC, 'No space left on device')
            write_json(path, value)

        self.store.write_json = flaky
        r = self.cp.run_once('PERIODIC')
        self.store.write_json = write_json
        self.assertEqual((r['status'], r['code']), ('FAILED', 'DISK_FULL'))
        self.assertEqual(self.store.latest_valid()[0], previous)


class CorruptionFallbackTest(_Base):
    def test_latest_valid_skips_corrupted(self):
        a, b = self.good(), self.good()
        data = bytearray((b / 'graph.posegraph').read_bytes())
        data[100] ^= 0xFF                                            # 확정 뒤 한 바이트 손상
        (b / 'graph.posegraph').write_bytes(bytes(data))
        path, skipped = self.store.latest_valid()
        self.assertEqual(path, a)
        self.assertTrue(any('HASH_MISMATCH' in s for s in skipped), skipped)
        (a / 'manifest.json').write_text('{broken')
        self.assertIsNone(self.store.latest_valid()[0])

    def test_staging_is_never_returned(self):
        self.saver.graph_mode = 'fail'
        self.cp.run_once('PERIODIC')
        self.assertIsNone(self.store.latest_valid()[0])


class ConsistencyTest(_Base):
    def test_map_change_during_save_is_time_skewed(self):
        first = self.good()
        self.saver.during_graph = lambda: self.history.add(make_grid(seed=3, stamp=2))
        r = self.cp.run_once('PERIODIC')
        self.assertEqual((r['status'], r['code']), ('CONFIRMED', 'TIME_SKEWED'))
        m = json.loads((Path(r['dir']) / 'manifest.json').read_text())
        self.assertEqual(m['consistency']['map_versions_during_save'], 2)
        # raster는 serialize 전 버전(저장 시점)과 일치
        self.assertEqual(m['integrity']['raster_matches_map_digest'], json.loads(
            (first / 'manifest.json').read_text())['integrity']['raster_matches_map_digest'])
        self.assertEqual(self.store.latest_valid(consistent_only=True)[0], first)
        self.assertEqual(json.loads((self.root / 'LATEST_CONSISTENT.json').read_text())['dir'], str(first))
        self.assertEqual(json.loads((self.root / 'LATEST.json').read_text())['dir'], r['dir'])

    def test_motion_is_time_skewed(self):
        self.saver.during_graph = lambda: setattr(self.saver, 'pose', (0.9, 0.25, 0.1))
        r = self.cp.run_once('PERIODIC')
        self.assertEqual(r['code'], 'TIME_SKEWED')

    def test_unknown_pose(self):
        self.saver.pose = None
        r = self.cp.run_once('PERIODIC')
        self.assertEqual(r['code'], 'UNKNOWN_MOTION')
        self.assertIsNone(self.store.latest_valid(consistent_only=True)[0])


class SchedulerTest(unittest.TestCase):
    def test_period_and_unchanged(self):
        s = core.Scheduler(30.0)
        self.assertIsNone(s.due(0.0, None, False))
        self.assertIsNone(s.due(0.0, 'g1', False))                    # 세션 모름
        s.observe('s1', 'RUNNING')
        self.assertEqual(s.due(1.0, 'g1', False), 'PERIODIC')
        self.assertIsNone(s.due(30.9, 'g2', False))
        self.assertEqual(s.due(31.0, 'g2', False), 'PERIODIC')
        s.last_confirmed_grid = 'g2'
        self.assertIsNone(s.due(61.0, 'g2', False))
        self.assertEqual(s.skipped_unchanged, 1)
        self.assertEqual(s.due(91.0, 'g3', False), 'PERIODIC')

    def test_idle_manual_mapping_is_saved(self):
        s = core.Scheduler(30.0)
        s.observe('s1', 'IDLE')
        self.assertEqual(s.due(1.0, 'g1', False), 'PERIODIC')

    def test_busy_does_not_queue(self):
        s = core.Scheduler(30.0)
        s.observe('s1', 'RUNNING')
        self.assertEqual(s.due(0.0, 'g1', False), 'PERIODIC')
        for t in (30.0, 31.0, 40.0):
            self.assertIsNone(s.due(t, 'g2', True))
        self.assertEqual(s.skipped_busy, 1)
        self.assertEqual(s.due(60.0, 'g3', False), 'PERIODIC')

    def test_pause_stop_triggers_once_and_survive_busy(self):
        s = core.Scheduler(30.0)
        s.observe('s1', 'RUNNING')
        s.due(0.0, 'g1', False)
        s.observe('s1', 'PAUSE_REQUESTED')
        s.observe('s1', 'PAUSED')
        self.assertIsNone(s.due(1.0, 'g1', True))
        self.assertEqual(s.due(2.0, 'g1', False), 'ON_PAUSE')        # 지도가 같아도 전환 저장은 한 번
        self.assertIsNone(s.due(3.0, 'g1', False))
        s.observe('s1', 'PAUSED')
        self.assertIsNone(s.due(4.0, 'g1', False))
        s.observe('s1', 'STOP_REQUESTED')
        s.observe('s1', 'STOPPED')
        self.assertEqual(s.due(5.0, 'g1', False), 'ON_STOP')

    def test_session_change_resets(self):
        s = core.Scheduler(30.0)
        s.observe('s1', 'RUNNING')
        s.due(0.0, 'g1', False)
        s.last_confirmed_grid = 'g1'
        s.observe('s2', 'PAUSED')                                    # 새 세션의 첫 상태는 전환이 아니다
        self.assertEqual(s.due(1.0, 'g1', False), 'PERIODIC')

    def test_period_limits(self):
        for bad in (0, 4.9, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                core.Scheduler(bad)


class AsyncTest(_Base):
    def test_one_save_at_a_time(self):
        self.saver.graph_delay = 0.5
        self.assertTrue(self.cp.request('PERIODIC'))
        self.assertFalse(self.cp.request('PERIODIC'))
        self.assertTrue(self.cp.busy)
        self.cp.thread.join(5)
        self.assertFalse(self.cp.busy)
        self.assertEqual(self.saver.calls, ['raster', 'graph'])
        self.assertEqual(self.cp.last_result['status'], 'CONFIRMED')
        self.assertEqual(json.loads((self.root / 'STATUS.json').read_text())['status'], 'CONFIRMED')

    def test_shutdown_aborts_and_keeps_previous(self):
        previous = self.good()
        self.saver.graph_delay = 0.5
        self.cp.request('PERIODIC')
        time.sleep(0.1)
        self.cp.shutdown(wait_s=3)
        self.assertEqual((self.cp.last_result['status'], self.cp.last_result['code']), ('FAILED', 'ABORTED_SHUTDOWN'))
        self.assertEqual(self.store.latest_valid()[0], previous)
        self.assertFalse(self.cp.request('PERIODIC'))

    def test_saver_exception_does_not_escape(self):
        def boom(d):
            raise RuntimeError('unexpected')

        self.saver.save_raster = boom
        self.assertTrue(self.cp.request('PERIODIC'))
        self.cp.thread.join(5)
        self.assertEqual(self.cp.last_result['code'], 'INTERNAL')
        self.assertFalse(self.cp.busy)


class ForcedKillTest(unittest.TestCase):
    """저장 도중 프로세스를 SIGKILL: 이전 정상본 보존, 다음 시작에서 INTERRUPTED 표시."""

    CHILD = textwrap.dedent('''
        import sys, time
        sys.path[:0] = [{central!r}, {agent!r}, {tests!r}]
        import map_checkpoint_core as core, test_map_checkpoint as t
        from limo_robot_agent.local_process import write_json
        root = t.Path(sys.argv[1])
        store = core.CheckpointStore(root, write_json)
        h = core.GridHistory(); h.add(t.make_grid()); saver = t.FakeSaver(h)
        ctx = {{'central_session': t.SESSION, 'mapping': 'RUNNING'}}
        cp = core.Checkpointer(store, saver, h, lambda: ctx, min_free_bytes=1, log=lambda s: None)
        assert cp.run_once('PERIODIC')['status'] == 'CONFIRMED'
        saver.during_graph = lambda: (print('IN_SAVE', flush=True), time.sleep(60))
        cp.run_once('PERIODIC')
    ''')

    def test_sigkill_mid_save(self):
        root = tmpdir('ckpt_kill_')
        code = self.CHILD.format(central=str(CAND / 'central'), agent=str(AGENT), tests=str(HERE))
        p = subprocess.Popen([sys.executable, '-s', '-B', '-c', code, str(root)], stdout=subprocess.PIPE, text=True)
        self.assertEqual(p.stdout.readline().strip(), 'IN_SAVE')
        p.send_signal(signal.SIGKILL)
        p.wait(10)
        p.stdout.close()
        store = core.CheckpointStore(root, write_json)
        staging = root / SESSION / 'ckpt_000002.staging'
        self.assertTrue(staging.is_dir())
        self.assertEqual(store.latest_valid()[0], root / SESSION / 'ckpt_000001')
        self.assertEqual(store.recover(), [str(staging)])
        self.assertEqual(json.loads((staging / 'status.json').read_text())['status'], 'INTERRUPTED')
        self.assertEqual(store.recover(), [])                          # 두 번째는 표시할 것 없음
        self.assertTrue(staging.is_dir())                              # 지우지 않음
        h = core.GridHistory()
        h.add(make_grid())
        cp = core.Checkpointer(store, FakeSaver(h), h, lambda: {'central_session': SESSION}, min_free_bytes=1, log=lambda s: None)
        self.assertEqual(Path(cp.run_once('PERIODIC')['dir']).name, 'ckpt_000003')


class RealDiskFullTest(unittest.TestCase):
    """실제 ENOSPC: 비특권 mount namespace의 작은 tmpfs(256 KiB)에서 저장. namespace를 못 만들면 실패로 처리한다."""

    CHILD = textwrap.dedent('''
        import json, sys
        sys.path[:0] = [{central!r}, {agent!r}, {tests!r}]
        import map_checkpoint_core as core, test_map_checkpoint as t
        from limo_robot_agent.local_process import write_json
        root = t.Path(sys.argv[1]) / 'store'
        store = core.CheckpointStore(root, write_json)
        h = core.GridHistory(); h.add(t.make_grid()); saver = t.FakeSaver(h)
        cp = core.Checkpointer(store, saver, h, lambda: {{'central_session': t.SESSION}}, min_free_bytes=1, log=lambda s: None)
        first = cp.run_once('PERIODIC')
        cp.last_size = 0                                   # 여유 검사를 통과시켜 저장 중 실제 ENOSPC가 나게 한다
        orig = t.write_graph
        t.write_graph = lambda d, size=5000, magic=True: orig(d, size=400000, magic=magic)
        second = cp.run_once('PERIODIC')
        path, _ = store.latest_valid()
        print(json.dumps({{'first': first, 'second': second, 'latest': str(path)}}))
    ''')

    def test_enospc_on_real_filesystem(self):
        mnt = tmpdir('ckpt_tmpfs_')
        code = self.CHILD.format(central=str(CAND / 'central'), agent=str(AGENT), tests=str(HERE))
        r = subprocess.run(['unshare', '-rm', 'bash', '-c', 'mount -t tmpfs -o size=256k tmpfs "$1" && exec "$2" -s -B -c "$3" "$1"',
                            'x', str(mnt), sys.executable, code], capture_output=True, text=True, timeout=60)
        self.assertEqual(r.returncode, 0, r.stderr[-800:])
        out = json.loads(r.stdout.strip().splitlines()[-1])
        self.assertEqual(out['first']['status'], 'CONFIRMED', out)
        self.assertEqual((out['second']['status'], out['second']['code']), ('FAILED', 'DISK_FULL'), out)
        self.assertEqual(out['latest'], out['first']['dir'], out)


class ExistingSaverReuseTest(unittest.TestCase):
    """기존 map_save_worker.RosSaver를 그대로 써서 저장 호출이 맞게 이어지는지(가짜 map_saver_cli·가짜 서비스 client)."""

    @classmethod
    def setUpClass(cls):
        try:
            from limo_robot_agent import map_save_worker
            import slam_toolbox.srv                                   # noqa: F401
        except ImportError as exc:
            raise AssertionError('ROS Humble과 slam_toolbox를 source해야 합니다: %s' % exc)
        import map_checkpoint_node
        cls.msw, cls.node_mod = map_save_worker, map_checkpoint_node

    def make(self, grid, graph_code=0, saver_script_exit=0, delay=0.0):
        d = tmpdir('ckpt_reuse_')
        npy = d / 'grid.json'
        npy.write_text(json.dumps({'w': grid.width, 'h': grid.height, 'res': grid.resolution, 'origin': grid.origin,
                                   'data': list(np.frombuffer(grid.data, dtype=np.int8).tolist())}))
        script = d / 'fake_map_saver_cli'
        script.write_text(textwrap.dedent('''\
            #!{py}
            import json, sys, time
            sys.path[:0] = [{central!r}, {agent!r}, {tests!r}]
            import numpy as np, test_map_checkpoint as t, map_checkpoint_core as core
            open({argsfile!r}, 'w').write(json.dumps(sys.argv[1:]))
            time.sleep({delay})
            g = json.load(open({grid!r}))
            grid = core.Grid(g['w'], g['h'], g['res'], tuple(g['origin']), 'map', 1, np.array(g['data'], dtype=np.int8).tobytes())
            prefix = t.Path(sys.argv[sys.argv.index('-f') + 1])
            t.write_map(prefix.parent, grid, name=prefix.name, image=prefix.name + '.pgm')
            sys.exit({code})
        ''').format(py=sys.executable, central=str(CAND / 'central'), agent=str(AGENT), tests=str(HERE), grid=str(npy),
                    argsfile=str(d / 'args.json'), code=saver_script_exit, delay=delay))
        script.chmod(0o755)

        class Future:
            def done(self):
                return True

            def result(self):
                return type('R', (), {'result': graph_code})()

        class Client:
            requests = []

            def service_is_ready(self):
                return True

            def call_async(self, req):
                self.requests.append(req.filename)
                write_graph(Path(req.filename).parent)
                return Future()

        client = Client()
        node = type('N', (), {'create_client': lambda self, t, n: (setattr(client, 'name', n), client)[1]})()
        robot = self.node_mod.RobotAdapter(node)
        robot.map_meta, robot.map_version, robot.pose = {'known_cells': 10}, 'v1', [0.0, 0.0, 0.0]
        old = (self.msw.WARMUP_S, os.environ.get('PYTHONPATH'))
        self.msw.WARMUP_S = 0.0
        os.environ['PYTHONPATH'] = str(AGENT) + os.pathsep + (old[1] or '')
        self.addCleanup(lambda: (setattr(self.msw, 'WARMUP_S', old[0]), os.environ.__setitem__('PYTHONPATH', old[1] or '')))
        saver = self.msw.RosSaver(robot, free_thresh=core.FREE_THRESH)
        saver.map_saver = script
        return saver, client, d

    def run_checkpoint(self, saver, grid):
        root = tmpdir('ckpt_reuse_root_')
        h = core.GridHistory()
        h.add(grid)
        cp = core.Checkpointer(core.CheckpointStore(root, write_json), saver, h, lambda: {'central_session': SESSION},
                               min_free_bytes=1, log=lambda s: None)
        return cp.run_once('PERIODIC'), root

    def test_confirmed_through_existing_saver(self):
        grid = make_grid()
        saver, client, d = self.make(grid)
        r, root = self.run_checkpoint(saver, grid)
        self.assertEqual(r['status'], 'CONFIRMED', r)
        self.assertEqual(client.name, '/slam_toolbox/serialize_map')
        self.assertTrue(client.requests[0].endswith('ckpt_000001.staging/graph'), client.requests)
        args = json.loads((d / 'args.json').read_text())
        self.assertIn('--free', args)
        self.assertEqual(args[args.index('--free') + 1], '0.196')
        self.assertIn('--fmt', args)

    def test_existing_saver_errors_propagate(self):
        grid = make_grid()
        for kwargs, code in (({'saver_script_exit': 1}, 'RASTER_FAILED'), ({'graph_code': 255}, 'POSEGRAPH_FAILED')):
            saver, _, _ = self.make(grid, **kwargs)
            r, root = self.run_checkpoint(saver, grid)
            self.assertEqual((r['status'], r['code']), ('FAILED', code), r)
            self.assertIsNone(core.CheckpointStore(root, write_json).latest_valid()[0])

    def test_child_saver_dies_with_parent(self):
        """저장 노드가 강제 종료되면 map_saver_cli 자식도 남지 않는다(기존 spawn_owned의 PDEATHSIG)."""
        d = tmpdir('ckpt_orphan_')
        pidfile = d / 'pid'
        code = textwrap.dedent('''
            import os, sys, time
            sys.path.insert(0, {agent!r})
            os.environ['PYTHONPATH'] = {agent!r}
            from limo_robot_agent.local_process import spawn_owned
            # 경로는 따옴표 중첩을 피해 argv로 넘긴다
            spawn_owned([sys.executable, '-c', 'import os,sys,time;open(sys.argv[1],"w").write(str(os.getpid()));time.sleep(60)',
                         {pid!r}])
            time.sleep(60)
        ''').format(agent=str(AGENT), pid=str(pidfile))
        p = subprocess.Popen([sys.executable, '-s', '-B', '-c', code])
        try:
            for _ in range(200):
                if pidfile.exists() and pidfile.read_text():
                    break
                time.sleep(0.05)
            self.assertTrue(pidfile.exists() and pidfile.read_text(), '자식이 시작되지 않았다(returncode=%s)' % p.poll())
            child = int(pidfile.read_text())
            self.assertTrue(Path('/proc/%d' % child).exists(), '강제 종료 전에 자식이 살아 있어야 한다')
        finally:
            p.send_signal(signal.SIGKILL)
            p.wait(10)
        for _ in range(100):
            try:
                state = Path('/proc/%d/stat' % child).read_text().split(')')[-1].split()[0]
            except OSError:
                state = 'GONE'
            if state in ('GONE', 'Z'):
                break
            time.sleep(0.05)
        self.assertIn(state, ('GONE', 'Z'))


class ToolTest(_Base):
    def run_tool(self, *args):
        r = subprocess.run([sys.executable, '-s', '-B', str(CAND / 'central/map_checkpoint_tool.py'), *args], capture_output=True,
                           text=True, timeout=30)
        return r.returncode, json.loads(r.stdout)

    def test_latest_verify_list_read_only(self):
        final = self.good()
        self.saver.graph_mode = 'fail'
        self.cp.run_once('PERIODIC')
        before = {str(p): p.stat().st_mtime_ns for p in self.root.rglob('*')}
        rc, out = self.run_tool('latest', str(self.root))
        self.assertEqual((rc, out['dir']), (0, str(final)))
        self.assertIn('NO_AUTO_RESTORE', out['restore_policy'])
        self.assertEqual(self.run_tool('verify', str(final))[0], 0)
        rc, listing = self.run_tool('list', str(self.root))
        self.assertEqual([e['status'] for e in listing], ['CONFIRMED', 'FAILED'])
        self.assertEqual({str(p): p.stat().st_mtime_ns for p in self.root.rglob('*')}, before)
        missing = self.root / 'nope'
        self.assertEqual(self.run_tool('latest', str(missing))[0], 2)
        self.assertFalse(missing.exists())


class NodeSafetySurfaceTest(unittest.TestCase):
    """정적 확인: 체크포인트 코드에는 속도·승인·임무로 가는 발행자·클라이언트가 없다."""

    SRC = {n: (CAND / 'central' / n).read_text() for n in ('map_checkpoint_core.py', 'map_checkpoint_node.py', 'map_checkpoint_tool.py')}

    def test_no_publishers_actions_or_deletes(self):
        for name, src in self.SRC.items():
            tree = ast.parse(src)
            calls = [ast.unparse(n.func) for n in ast.walk(tree) if isinstance(n, ast.Call)]
            for c in calls:
                self.assertFalse(c.endswith(('create_publisher', 'create_service', 'ActionClient', 'send_goal_async')), (name, c))
                self.assertFalse(c.endswith(('rmtree', 'os.remove', 'unlink', 'rmdir', 'shutil.move')), (name, c))
            for word in ('cmd_vel', '/d5/goal', '/d5/operator', 'reset_latch', 'explore/resume', 'navigate_to_pose'):
                self.assertNotIn(word, src, (name, word))

    def test_subscriptions_only_map_and_gate_status(self):
        tree = ast.parse(self.SRC['map_checkpoint_node.py'])
        topics = [n.args[1].value for n in ast.walk(tree) if isinstance(n, ast.Call) and ast.unparse(n.func).endswith('create_subscription')]
        self.assertEqual(sorted(topics), ['/d5/gate/status', '/map'])

    def test_context_ignores_saved_map(self):
        import map_checkpoint_node as node
        ok = node.context_from_gate({'central_session': 's', 'mapping': 'RUNNING', 'map': {'live': True, 'map_id': 'm'},
                                     'localization': {'ok': True, 'pose': [1, 2, 3]}})
        self.assertEqual(ok['pose'], [1, 2, 3])
        self.assertIsNone(node.context_from_gate({'central_session': 's', 'map': {'live': False}}))
        self.assertIsNone(node.context_from_gate({'map': {'live': True}}))
        self.assertIsNone(node.context_from_gate('garbage'))
        self.assertIsNone(node.context_from_gate({'central_session': 's', 'map': {'live': True},
                                                  'localization': {'ok': False, 'pose': [9, 9, 9]}})['pose'])

    def test_agent_module_path_check(self):
        import map_checkpoint_node as node
        with self.assertRaises(FileNotFoundError):
            node.load_agent_saver(tmpdir('ckpt_noagent_'))


class UnchangedSafetyFilesTest(unittest.TestCase):
    """기존 PAUSE/STOP 저장·승인·속도 경로 파일은 기준(M6c4)과 바이트 단위로 같다. 바뀐 것은 launch 1개와 새 파일 3개."""

    def test_only_intended_differences(self):
        def tree(root):
            return {str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest() for p in root.rglob('*')
                    if p.is_file() and '__pycache__' not in p.parts and 'runs' not in p.parts}

        base, new = tree(BASE), tree(CAND)
        changed = sorted(k for k in set(base) & set(new) if base[k] != new[k])
        added = sorted(set(new) - set(base))
        removed = sorted(set(base) - set(new))
        # [V3 통합 2026-11-29] 체크포인트 외에 V3에서 의도적으로 바꾼 파일(구조 정리·arm 결속·종료 예외). 이 목록 밖의 변경은 실패다.
        v3 = ['central/central_core.py', 'central/central_ingress.py', 'central/central_replay.launch.py', 'central/depth_delivery.py',
              'edge_link/central_local.py', 'edge_link/central_net.py', 'edge_link/d5_command_binder.py', 'edge_link/edge_watchdog_relay.py',
              'gate/goal_gate_core.py', 'gate/goal_gate_node.py',
              'edge_link/edge_clock_reporter.py',             # [V3b] 종료 경합 규칙
              'gate/watchdog_bridge.py']                      # [V3c] 종료 경합 규칙
        self.assertEqual(changed, sorted(['launch/d5_central.launch.py'] + v3))
        self.assertEqual(added, ['central/map_checkpoint_core.py', 'central/map_checkpoint_node.py', 'central/map_checkpoint_tool.py',
                                 'launch/lifecycle_policy.py', 'launch/wait_for_tf.py', 'safety/stall_detector_node.py'])   # [V3b]
        self.assertEqual([r for r in removed if '/runs/' not in r], [])


class LaunchTest(unittest.TestCase):
    """launch setup()을 실제 LaunchContext로 해석(노드 실행 없음). 기본값에서 기준과 같고, 켜면 가드 밖 프로세스 1개만 늘어난다."""

    @classmethod
    def setUpClass(cls):
        try:
            from launch import LaunchContext                          # noqa: F401
        except ImportError as exc:
            raise AssertionError('ROS Humble launch 모듈이 필요합니다: %s' % exc)

        def load(root, alias):
            spec = importlib.util.spec_from_file_location(alias, root / 'launch/d5_central.launch.py')
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)
            return mod

        cls.new, cls.old = load(CAND, 'ckpt_launch'), load(BASE, 'base_launch')
        cls.config = EXP.parents[1] / 'capstone_ws/src/limo_capstone/config'

    def run_setup(self, mod, **over):
        from launch import LaunchContext
        ctx = LaunchContext()
        run_dir = tmpdir('ckpt_launch_')
        args = {'mode': 'gazebo_distributed', 'nav2': 'false', 'explore': 'false', 'plan_only': 'false', 'run_dir': str(run_dir),
                'ipc': str(run_dir / 's'), 'scan_core': '', 'capstone_config': str(self.config), 'tf_audit_executable': '',
                'depth': 'false', 'decoder_executable': '', 'map_yaml': '', 'map_id': '', 'map_version': '',
                'require_safety_status': '', 'nav_profile': 'base', 'amcl_params': '', 'supervision': '', 'clock_sync': '',
                'safety_profile': 'gazebo', 'frontier': 'stock', 'frontier_executable': '', 'frontier_sha256': ''}
        if mod is self.new:
            args.update(checkpoint='false', checkpoint_period_s='30', checkpoint_dir='')
        args.update(over)
        for k, v in args.items():
            ctx.launch_configurations[k] = v
        return mod.setup(ctx), run_dir

    @staticmethod
    def summarize(action):
        from launch.actions import ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler
        from launch_ros.actions import Node
        text = lambda subs: ''.join(getattr(s, 'text', str(s)) for s in subs)
        if isinstance(action, Node):
            return ('Node', action._Node__package, text(action._Node__node_executable))
        if isinstance(action, ExecuteProcess):
            return ('Exec', [text(p) for p in action.cmd])
        if isinstance(action, IncludeLaunchDescription):
            return ('Include', [(k if isinstance(k, str) else text(k), v if isinstance(v, str) else text(v))
                                for k, v in action.launch_arguments])
        if isinstance(action, RegisterEventHandler):
            return ('Guard',)
        return (type(action).__name__,)

    def normalized(self, actions, run_dir, root):
        return [eval(repr(self.summarize(a)).replace(str(run_dir), '<RUN>').replace(str(root), '<CAND>')) for a in actions]  # noqa: S307

    def test_default_is_identical_to_base(self):
        old, d0 = self.run_setup(self.old)
        new, d1 = self.run_setup(self.new)
        o, n = self.normalized(old, d0, BASE), self.normalized(new, d1, CAND)
        # [V3 구조 정리] 의도된 차이만 걸러 낸다: M6c4의 '그래프 전체 Shutdown' 처리기(감시 대상마다 1개) → V3 수명 정책 처리기 1개,
        # D3 include의 guard_policy:=none. 체크포인트 기본값(끔)은 그대로 '추가 동작 없음'이어야 한다.
        self.assertGreaterEqual(sum(x == ('Guard',) for x in o), 2)
        self.assertEqual(sum(x == ('Guard',) for x in n), 1)
        o = [x for x in o if x != ('Guard',)]
        n = [('Include', [kv for kv in x[1] if kv != ('guard_policy', 'none')]) if x[0] == 'Include' else x for x in n if x != ('Guard',)]
        self.assertEqual(o, n)

    def test_enabled_adds_one_unguarded_process(self):
        off, d0 = self.run_setup(self.new)
        on, d1 = self.run_setup(self.new, checkpoint='true')
        a, b = self.normalized(off, d0, CAND), self.normalized(on, d1, CAND)
        extra = [x for x in b if x[0] == 'Exec' and any('map_checkpoint_node.py' in s for s in x[1])]
        self.assertEqual(len(extra), 1)
        self.assertEqual([x for x in b if x not in extra], a)
        # 감시 가드(OnProcessExit → 그래프 종료) 수가 같다 = 저장 노드에는 가드를 걸지 않았다.
        self.assertEqual(sum(x == ('Guard',) for x in a), sum(x == ('Guard',) for x in b))
        cmd = extra[0][1]
        self.assertIn('checkpoint_dir:=<RUN>/checkpoints', cmd)
        self.assertIn('period_s:=30.0', cmd)
        self.assertIn('use_sim_time:=true', cmd)
        src = (CAND / 'launch/d5_central.launch.py').read_text()
        self.assertNotIn('guards.append(checkpoint', src)
        block = src[src.index('# [Claude-05 지도 체크포인트 A안]'):src.index("    if get('nav2') == 'true':")]
        self.assertNotIn('guards', block)

    def test_rejections(self):
        for over in ({'checkpoint': 'yes'}, {'checkpoint': 'true', 'checkpoint_period_s': '2'},
                     {'checkpoint_dir': '/var/tmp/x'}, {'checkpoint_period_s': '10'}):
            with self.assertRaises(ValueError, msg=over):
                self.run_setup(self.new, **over)

    def test_saved_map_mode_rejected(self):
        d = tmpdir('ckpt_map_')
        (d / 'map.yaml').write_text('image: map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\nnegate: 0\n'
                                    'occupied_thresh: 0.65\nfree_thresh: 0.196\n')
        with self.assertRaises(ValueError) as cm:
            self.run_setup(self.new, mode='gazebo_navigation', map_yaml=str(d / 'map.yaml'), checkpoint='true')
        self.assertIn('체크포인트', str(cm.exception))


if __name__ == '__main__':
    unittest.main(verbosity=2)
