"""[d52] 현장 도구의 노트북 시험(ROS·LIMO 없음): 잠금 확인 거부, 빈 기록 FAIL, 설정 사본 한 줄 차이, 정렬 투영.

학습 메모: ros2·pgrep 은 PATH 앞의 가짜 명령으로 바꾼다. 실제 로봇·ROS 그래프 동작을 검증하지 않는다.
실행(저장소 어디서든): /usr/bin/python3 -B -m unittest tests/test_d52.py
"""
import json
import os
import sqlite3
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parents[1]
sys.path[:0] = [str(HERE / 'field'), str(HERE / 'tools')]
import check_scene as C  # noqa: E402
import register_loss as R  # noqa: E402

FULL = {'/camera/depth/image_raw': 150, '/camera/depth/camera_info': 150, '/depth_obstacles/points': 40, '/scan': 50, '/tf_static': 1}

FAKE_ROS2 = r'''#!/usr/bin/env python3
import os, sqlite3, sys, json
a = sys.argv[1:]
if a[:2] == ['param', 'get']:
    if a[2] == '/light_safety':
        print(os.environ.get('FAKE_OUTPUT', 'String value is: /cmd_vel_locked'))
    else:
        print('Boolean value is: True')
elif a[:2] == ['param', 'dump']:
    print('depth_align: true')
elif a[:2] == ['topic', 'info']:
    print(os.environ.get('FAKE_INFO', "Unknown topic '/cmd_vel'"))
elif a[:2] == ['bag', 'record']:
    out = a[a.index('-o') + 1]
    os.makedirs(out)
    c = sqlite3.connect(out + '/bag_0.db3')
    c.execute('create table topics(id integer primary key, name text)')
    c.execute('create table messages(id integer primary key, topic_id int)')
    for i, (n, k) in enumerate(json.loads(os.environ.get('FAKE_COUNTS', '{}')).items(), 1):
        c.execute('insert into topics values(?,?)', (i, n))
        c.executemany('insert into messages(topic_id) values(?)', [(i,)] * k)
    c.commit()
'''


class Judge(unittest.TestCase):
    def test_empty_is_fail(self):
        why = C.judge({}, 5, False, 'ok')
        self.assertEqual(len(why), 5)

    def test_full_is_pass_and_lock_failure_is_fail(self):
        self.assertEqual(C.judge(FULL, 5, False, 'ok'), [])
        self.assertTrue(C.judge(FULL, 5, False, 'limo_base 프로세스가 실행 중'))
        self.assertTrue(C.judge(FULL, 5, True, 'ok'))                  # RGB 를 요구했는데 컬러 없음


class Script(unittest.TestCase):
    def run_scene(self, scene='V_a', base_running=False, session=None, **env):
        tmp = Path(tempfile.mkdtemp(prefix='d52t_'))
        fake = tmp / 'bin'
        fake.mkdir()
        (fake / 'ros2').write_text(FAKE_ROS2)
        (fake / 'pgrep').write_text('#!/bin/sh\nexit %d\n' % (0 if base_running else 1))
        for p in fake.iterdir():
            p.chmod(0o755)
        session = session or str(tmp / 's')
        e = dict(os.environ, PATH=f'{fake}:{os.environ["PATH"]}', NO_SOURCE='1', MIN_FREE_KB='1', PYTHONDONTWRITEBYTECODE='1', **env)
        r = subprocess.run(['bash', str(HERE / 'field/record_scene.sh'), session, scene, '3', 'code=V', 'cmd=앞으로 가'],
                           env=e, capture_output=True, text=True, timeout=60)
        return r, Path(session)

    def test_refuses_when_base_running_or_unlocked_or_silent(self):
        for kw in (dict(base_running=True), dict(FAKE_OUTPUT='String value is: /cmd_vel'), dict(FAKE_OUTPUT='Node not found'),
                   dict(FAKE_INFO=''), dict(FAKE_INFO='Publisher count: 1')):
            r, s = self.run_scene(**kw)
            self.assertEqual(r.returncode, 5, r.stderr)
            self.assertFalse((s / 'V_a').exists())

    def test_pass_row_then_no_overwrite(self):
        r, s = self.run_scene(FAKE_COUNTS=json.dumps(FULL))
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        row = json.loads((s / 'scenes.jsonl').read_text())
        self.assertEqual((row['result'], row['split'], row['odom'], row['depth_align']), ('PASS', 'eval_only', 'none', True))
        self.assertEqual(row['meta']['cmd'], '앞으로 가')
        self.assertTrue(row['sha256'])
        again, _ = self.run_scene(session=str(s), FAKE_COUNTS=json.dumps(FULL))
        self.assertEqual(again.returncode, 2)

    def test_empty_bag_is_fail_and_kept(self):
        r, s = self.run_scene(FAKE_COUNTS='{}')
        self.assertEqual(r.returncode, 1, r.stderr)
        self.assertTrue((s / 'V_a/bag').is_dir())


class Variant(unittest.TestCase):
    def test_one_line_and_refuses_existing(self):
        bundle = ROOT / 'experiments/d28_light_onboard_20261202_L1a0/deploy/dist/nav_1202_2115'
        out = Path(tempfile.mkdtemp(prefix='d52v_')) / 'v'
        cmd = ['bash', str(HERE / 'field/make_align_variant.sh'), str(bundle), str(out)]
        self.assertEqual(subprocess.run(cmd, capture_output=True).returncode, 0)
        self.assertEqual((out / 'change.diff').read_text().count('depth_align: false'), 1)
        self.assertEqual(subprocess.run(cmd, capture_output=True).returncode, 2)


class Projection(unittest.TestCase):
    def test_identity_extrinsic_keeps_pixel(self):
        p = np.array([[0.1, 0.2, 1.0]])
        u, v, z = R.to_color_pixels(p, t=np.zeros(3), q=(0, 0, 0, 1), k=(400, 400, 320, 200))
        np.testing.assert_allclose([u[0], v[0], z[0]], [360, 280, 1.0])

    def test_colour_camera_offset_to_left_shifts_image_right(self):
        p = np.array([[0.0, 0.0, 1.0]])
        u, _, _ = R.to_color_pixels(p, t=np.array([0, 0.03, 0]), q=(0, 0, 0, 1), k=(400, 400, 320, 200))
        self.assertAlmostEqual(u[0], 320 + 400 * 0.03)                 # 카메라가 왼쪽으로 가면 같은 점은 오른쪽에 보인다


if __name__ == '__main__':
    unittest.main()
