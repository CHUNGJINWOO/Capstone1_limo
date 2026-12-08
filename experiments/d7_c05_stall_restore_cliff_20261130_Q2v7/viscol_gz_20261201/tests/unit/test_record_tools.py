"""Gazebo 재개 전에 추가한 기록·확인 도구의 단위 확인(ROS·Gazebo 없음: ros2는 대역 스크립트).
실행: D5_TEST_TMP=<임시 폴더> python3 -s -B tests/unit/test_record_tools.py   (임시 파일은 지우지 않는다)"""
import math
import os
import shutil
import subprocess
import sys
import tempfile
import textwrap
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'tests/gazebo'))
import lidar_match as L  # noqa: E402
import tilt_check as T  # noqa: E402

T0 = 1000.0


def tmp():
    return Path(tempfile.mkdtemp(prefix='record_', dir=os.environ.get('D5_TEST_TMP') or None))


class Tilt(unittest.TestCase):
    def run_dir(self, n=600, roll=0.0, dz=0.0, cut=0, hole=False, tail='', gt3d=True):
        d = tmp()
        rows, planar = [], []
        for i in range(n):
            t = T0 + 0.02 * i + (1.1 if i > 1 else 0.0)                 # 시작 직후의 기록 공백(실측과 같은 모양)
            r = math.radians(roll) if i > 400 else 0.0
            z = 0.045 + (dz if i > 400 else 0.0)
            planar.append('%.4f,0,0,0,0,0' % t)
            if not (cut and i >= n - cut) and not (hole and 300 <= i < 340):
                rows.append('%.4f,10.09,-6.98,%.4f,%.6f,0,0,%.6f' % (t, z, math.sin(r / 2), math.cos(r / 2)))
        (d / 'gt.csv').write_text('\n'.join(planar) + '\n')
        if gt3d:
            (d / 'gt3d.csv').write_text('\n'.join(rows) + '\n' + tail)
        return d

    def test_clear_and_fail(self):
        r = T.check(self.run_dir())
        self.assertEqual(r['status'], 'CLEAR', r)
        for kw in (dict(roll=15), dict(dz=0.05), dict(dz=-0.05)):
            self.assertEqual(T.check(self.run_dir(**kw))['status'], 'FAIL', kw)
        self.assertEqual(T.check(self.run_dir(tail='999,1,2'))['status'], 'CLEAR')   # 미완성 마지막 줄

    def test_invalid_is_not_pass(self):
        for kw in (dict(gt3d=False), dict(cut=100), dict(hole=True), dict(n=30), dict(tail='1,2,3\n')):
            self.assertEqual(T.check(self.run_dir(**kw))['status'], 'DATA_INVALID', kw)
        self.assertEqual(T.main([str(self.run_dir(gt3d=False))]), 1)


class LidarMatch(unittest.TestCase):
    def test_missing_data(self):
        self.assertEqual(L.match(tmp(), ROOT.parents[2], {})['status'], 'DATA_INVALID')

    def test_cast(self):
        import numpy as np
        wall = np.array([[1.0, -1.0, 1.0, 1.0]])
        got = L.cast(wall, 0.0, 0.0, np.array([0.0, math.pi / 4 * 0.9, math.pi]))
        self.assertAlmostEqual(got[0], 1.0)
        self.assertAlmostEqual(got[1], 1.0 / math.cos(math.pi / 4 * 0.9))
        self.assertTrue(math.isinf(got[2]))


class BagBlock(unittest.TestCase):
    """local_side.sh 전체를 ros2 대역으로 돌린다. 대역 bag은 파이썬 기본 SIGINT(KeyboardInterrupt)로만 metadata를 쓴다 —
    백그라운드의 SIGINT 무시가 풀리지 않으면 BAG_FORCED_KILL이 된다."""
    STUB = textwrap.dedent('''\
        #!/usr/bin/python3
        import signal, sys, time
        from pathlib import Path
        a = sys.argv[1:]
        Path(__file__).with_name('calls.txt').open('a').write(' '.join(a) + '\\n')
        if a[0] == 'bag':
            out = Path(a[a.index('-o') + 1]); out.mkdir()
            try:
                time.sleep(60)
            except KeyboardInterrupt:
                (out / 'metadata.yaml').write_text('ok\\n')
            sys.exit(0)
        signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
        time.sleep(60)
        ''')

    def run_script(self, record):
        d = tmp()
        (d / 'tests/vnet').mkdir(parents=True)
        (d / 'tests/gazebo').mkdir(parents=True)
        (d / 'candidate').mkdir()
        (d / 'bin').mkdir()
        (d / 'out').mkdir()
        shutil.copy(ROOT / 'tests/vnet/local_side.sh', d / 'tests/vnet/local_side.sh')
        (d / 'tests/gazebo/drv.py').write_text('import time; time.sleep(1.5); print("driver done")\n')
        stub = d / 'bin/ros2'
        stub.write_text(self.STUB)
        stub.chmod(0o755)
        env = {'PATH': '%s:/usr/sbin:/usr/bin:/sbin:/bin' % (d / 'bin'), 'HOME': os.environ['HOME']}
        if record is not None:
            env['D5_RECORD_SCAN'] = record
        p = subprocess.run(['bash', str(d / 'tests/vnet/local_side.sh'), '/none', str(d / 'tests/gazebo/drv.py'), str(d / 'out'), 'automap'],
                           env=env, capture_output=True, text=True, timeout=90, stdin=subprocess.DEVNULL)
        return d, p

    def test_record_on_closes_bag(self):
        d, p = self.run_script('1')
        self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
        self.assertEqual((d / 'out/bag_status.txt').read_text().split(), ['BAG_CLOSED', 'automap'])
        calls = (d / 'bin/calls.txt').read_text()
        self.assertIn('bag record --use-sim-time -s sqlite3 -o %s /clock /scan_slam /tf /tf_static /odom_nav2' % (d / 'out/bag_automap'), calls)

    def test_record_off_is_unchanged(self):
        for record in (None, '0'):
            d, p = self.run_script(record)
            self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
            self.assertFalse((d / 'out/bag_status.txt').exists())
            self.assertNotIn('bag', (d / 'bin/calls.txt').read_text())

    def test_original_script_differs_only_by_record_block(self):
        before = (ROOT / 'before/local_side.sh').read_text().split('\n')
        after = (ROOT / 'tests/vnet/local_side.sh').read_text().split('\n')
        import difflib
        removed = [l for l in difflib.ndiff(before, after) if l.startswith('- ')]
        self.assertEqual(removed, [])


class Observer(unittest.TestCase):
    def test_only_adds_gt3d(self):
        import difflib
        before = (ROOT / 'before/edge_observer.py').read_text().split('\n')
        after = (ROOT / 'tests/gazebo/edge_observer.py').read_text().split('\n')
        changed = [l for l in difflib.ndiff(before, after) if l.startswith('- ')]
        self.assertEqual(len(changed), 1, changed)                        # 파일 목록 줄만 바뀜
        self.assertIn("'/ground_truth/world_odom'", '\n'.join(after))
        self.assertNotIn('create_publisher', '\n'.join(after))

    def test_gt3d_line_format_matches_checker(self):
        src = (ROOT / 'tests/gazebo/edge_observer.py').read_text()
        fmt = src.split("files['gt3d'].write('")[1].split("' % (")[0]
        self.assertEqual(fmt, '%.4f,%.4f,%.4f,%.4f,%.6f,%.6f,%.6f,%.6f\\n')


if __name__ == '__main__':
    unittest.main(verbosity=2)
