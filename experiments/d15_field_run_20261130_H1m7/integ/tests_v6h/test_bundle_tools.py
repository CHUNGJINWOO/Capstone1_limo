"""[v6h 회귀] 복구용 v6g와 후보 v6h의 Edge 시작 스크립트·카메라 TF 인자를 비교한다. 로봇·네트워크·실제 키·ros2 launch 없음.

사용: ROS 환경(실차 launch가 찾는 패키지 포함)을 source한 뒤
      EDGE_TEST_DIR=<빈 폴더> python3 -s -B test_bundle_tools.py <v6g 묶음 폴더> <v6h 묶음 폴더>
학습 메모: 가짜 HOME의 setup.bash가 가짜 `ros2`를 PATH 맨 앞에 놓는다. 스크립트가 만든 launch 인자만 출력되며
  `FAKE_ROS2` 줄이 있어야 "실행 직전까지 갔다"는 양성 대조가 된다. 키 파일은 빈 파일이다.
"""
import importlib.util
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

G = Path(sys.argv.pop(1)).resolve()
H = Path(sys.argv.pop(1)).resolve()

CAM = {'D5_CAMERA_Z': '0.19', 'D5_CAMERA_PITCH': '0.03'}
SPLIT = {'D5_BASE_Z': '0.15', 'D5_CAMERA_Z': '0.04', 'D5_CAMERA_PITCH': '0.03'}
# 좌우 기울기를 쓰지 않는 구성: 두 묶음의 결과가 같아야 한다(기존 기능 회귀).
NO_ROLL = {'default': {}, 'camera': CAM, 'split_height': SPLIT, 'codec_rvl': {'D5_DEPTH_CODEC': 'rvl'},
           'all': dict(SPLIT, D5_DEPTH_CODEC='rvl')}


def start(bundle, stage='nobase', note=None, **env):
    """edge_start_stage.sh를 실행하고 (종료 코드, launch 인자, env.txt의 override 줄, 피어 XML, stderr)를 돌려준다."""
    with tempfile.TemporaryDirectory(dir=os.environ['EDGE_TEST_DIR']) as tmp:
        home = Path(tmp)
        (home / 'bin').mkdir()
        fake = home / 'bin/ros2'
        fake.write_text('#!/usr/bin/env bash\necho FAKE_ROS2\nprintf "%s\\n" "$@"\n')
        fake.chmod(0o755)
        ws = home / 'Capstone1_limo/robot_ws/install'
        ws.mkdir(parents=True)
        (ws / 'setup.bash').write_text('export PATH=%s/bin:$PATH\n' % home)
        (home / 'd5_keys_b/ks/enclaves/d5/edge_launch').mkdir(parents=True)
        (home / 'd5_keys_b/limo-01.hmac').touch()
        cmd = ['bash', str(bundle / 'field_tools/edge_start_stage.sh'), 'rec1', stage] + ([note] if note else [])
        p = subprocess.run(cmd, env=dict({'HOME': str(home), 'PATH': '/usr/bin:/bin', 'D6_BUNDLE': str(bundle)}, **env),
                           capture_output=True, text=True, timeout=60)
        norm = lambda s: s.replace(str(bundle), '<BUNDLE>').replace(str(home), '<HOME>')
        out = norm(p.stdout)
        launch = out.split('FAKE_ROS2\n', 1)[1].split() if 'FAKE_ROS2\n' in out else None
        d = home / 'field_20261130/rec1'
        overrides = next((l for l in (d / 'env.txt').read_text().splitlines() if l.startswith('launch_overrides=')), None) \
            if (d / 'env.txt').is_file() else None
        peers = (d / 'peers/link.xml').read_text() if (d / 'peers/link.xml').is_file() else None
        return p.returncode, launch, overrides, peers, p.stderr


class ScriptRegression(unittest.TestCase):
    def test_without_roll_g_and_h_are_identical(self):
        for label, env in NO_ROLL.items():
            with self.subTest(label):
                g, h = start(G, **env), start(H, **env)
                self.assertEqual(g[0], 0, g[4][-800:])
                self.assertEqual(h[0], 0, h[4][-800:])
                self.assertIsNotNone(h[1], '가짜 ros2까지 가지 않음')
                self.assertEqual(g[1:4], h[1:4])
                self.assertIn('start_base:=false', h[1])
                self.assertIn('allow_motor_drive:=false', h[1])
                self.assertFalse([a for a in h[1] if a.startswith('camera_roll')])
                self.assertTrue(h[3] and 'TAILSCALE_IP' in h[3])

    def test_stage_rules_unchanged(self):
        note = 'isolated test note 0123'
        for stage, base, drive in (('base', 'true', 'false'), ('drive', 'true', 'true')):
            g, h = start(G, stage, note), start(H, stage, note)
            self.assertEqual(g[1], h[1])
            self.assertIn('start_base:=' + base, h[1])
            self.assertIn('allow_motor_drive:=' + drive, h[1])
            for b in (G, H):
                r = start(b, stage)
                self.assertNotEqual(r[0], 0)
                self.assertIsNone(r[1])
        for b in (G, H):
            r = start(b, 'nobase', note)
            self.assertEqual((r[0], r[1]), (2, None))

    def test_invalid_values_refused_the_same_way(self):
        for env in ({'D5_CAMERA_Z': '0.19'}, dict(CAM, D5_CAMERA_Z='0.5'), dict(CAM, D5_CAMERA_PITCH='0.3'),
                    {'D5_BASE_Z': '0.15'}, dict(SPLIT, D5_CAMERA_Z='0.19'), {'D5_DEPTH_CODEC': 'png'}):
            with self.subTest(env=env):
                for b in (G, H):
                    r = start(b, **env)
                    self.assertNotEqual(r[0], 0)
                    self.assertIsNone(r[1])


class Roll(unittest.TestCase):
    def test_h_passes_roll_and_changes_nothing_else(self):
        base = start(H, **SPLIT)
        for value in ('0.0', '0.02', '-0.2', '0.2'):
            r = start(H, **dict(SPLIT, D5_CAMERA_ROLL=value))
            self.assertEqual(r[0], 0, r[4][-800:])
            self.assertIn('camera_roll:=' + value, r[1])
            self.assertEqual([a for a in r[1] if a != 'camera_roll:=' + value], base[1])
            self.assertIn('camera_roll:=' + value, r[2])

    def test_h_refuses_bad_roll(self):
        for env in ({'D5_CAMERA_ROLL': '0.02'}, dict(CAM, D5_CAMERA_ROLL='0.21'), dict(CAM, D5_CAMERA_ROLL='-0.21'),
                    dict(CAM, D5_CAMERA_ROLL='nan'), dict(CAM, D5_CAMERA_ROLL='inf'), dict(CAM, D5_CAMERA_ROLL='abc')):
            with self.subTest(env=env):
                r = start(H, **env)
                self.assertNotEqual(r[0], 0)
                self.assertIsNone(r[1])

    def test_rollback_bundle_ignores_roll(self):
        # 알려진 차이: v6g로 되돌리면 D5_CAMERA_ROLL은 거부되지 않고 적용되지 않는다. 순서서에 적어야 한다.
        r = start(G, **dict(CAM, D5_CAMERA_ROLL='0.02'))
        self.assertEqual(r[0], 0, r[4][-800:])
        self.assertFalse([a for a in r[1] if a.startswith('camera_roll')])


class CameraTf(unittest.TestCase):
    """v6h의 실제 launch 파일이 override를 static TF 발행기 인자까지 전달하는지 본다(프로세스 미기동)."""

    @classmethod
    def setUpClass(cls):
        spec = importlib.util.spec_from_file_location('edge_real_h', H / 'candidate/launch/d5_edge_real.launch.py')
        cls.M = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.M)

    def tf_args(self, **over):
        from launch import LaunchContext
        from launch.actions import GroupAction
        from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
        from launch_ros.actions import Node
        M = self.M
        with tempfile.TemporaryDirectory(dir=os.environ['EDGE_TEST_DIR']) as tmp:
            d = Path(tmp)
            for role in M.ROLES:
                e = d / 'ks/enclaves/d5' / role
                e.mkdir(parents=True)
                for f in M.ENCLAVE_FILES:
                    (e / f).touch()
            (d / 'run').mkdir()
            for n in ('gate', 'codec', 'clock.py', 'peers.xml'):
                (d / n).touch()
            (d / 'key').touch(mode=0o600)
            (d / 'site/limo_robot_agent').mkdir(parents=True)
            (d / 'site/limo_robot_agent/motion_watchdog.py').touch()
            ctx = LaunchContext()
            args = {a.name: perform_substitutions(LaunchContext(), a.default_value)
                    for a in M.generate_launch_description().entities if hasattr(a, 'default_value')}
            args.update(run_dir=str(d / 'run'), gate_executable=str(d / 'gate'), codec_executable=str(d / 'codec'),
                        clock_reporter=str(d / 'clock.py'), clock_key_file=str(d / 'key'), watchdog_site=str(d / 'site'))
            ctx.launch_configurations.update(args, **over)
            env = {'ROS_SECURITY_ENABLE': 'true', 'ROS_SECURITY_STRATEGY': 'Enforce', 'ROS_SECURITY_KEYSTORE': str(d / 'ks'),
                   'ROS_SECURITY_ENCLAVE_OVERRIDE': '/d5/edge_launch', 'FASTRTPS_DEFAULT_PROFILES_FILE': str(d / 'peers.xml')}
            saved, node, running = dict(os.environ), M.get_ros_node, M.check.__defaults__
            os.environ.update(env)
            os.environ.pop('ROS_LOCALHOST_ONLY', None)
            M.get_ros_node, M.check.__defaults__ = (lambda c: None), (lambda: [],)
            try:
                acts = M.setup(ctx)
            finally:
                M.get_ros_node, M.check.__defaults__ = node, running
                os.environ.clear()
                os.environ.update(saved)
            found = {}
            for g in (a for a in acts if isinstance(a, GroupAction)):
                for n in (x for x in g._GroupAction__actions if isinstance(x, Node)):
                    words = [perform_substitutions(ctx, normalize_to_list_of_substitutions(w))
                             for w in (n._Node__arguments or [])]
                    if '--child-frame-id' in words:
                        pairs = dict(zip(words[0::2], words[1::2]))
                        found[(pairs['--frame-id'], pairs['--child-frame-id'])] = pairs
            return found

    def test_defaults(self):
        t = self.tf_args()
        self.assertEqual(sorted(t), [('base_footprint', 'base_link'), ('base_link', 'camera_link')])
        self.assertEqual(t['base_footprint', 'base_link']['--z'], '0.0')
        cam = t['base_link', 'camera_link']
        self.assertEqual([cam[k] for k in ('--z', '--roll', '--pitch', '--yaw')], ['0.03', '0.0', '0.0', '0.0'])

    def test_overrides_reach_publishers(self):
        t = self.tf_args(base_footprint_z='0.15', camera_z='0.04', camera_pitch='0.03', camera_roll='-0.02')
        self.assertEqual(t['base_footprint', 'base_link']['--z'], '0.15')
        self.assertEqual(t['base_footprint', 'base_link']['--roll'], '0')
        cam = t['base_link', 'camera_link']
        self.assertEqual([cam[k] for k in ('--z', '--roll', '--pitch', '--yaw')], ['0.04', '-0.02', '0.03', '0.0'])


if __name__ == '__main__':
    unittest.main()
