"""[r3] 기존 LaunchTest 4건을 V3e 의미에 맞춰 옮김(2026-11-30): V3e launch에는 이미 checkpoint 인자가 있으므로
'기본값에서 기준과 같음'은 두 launch 모두 기본 인자로 비교하고, 나머지는 대상 launch의 checkpoint 끔/켬을 비교한다.

원본(P2c7 tests/test_map_checkpoint.py LaunchTest, M6c4 기준)과 달라진 점:
  1) 기준이 M6c4(체크포인트 인자 없음)가 아니라 V3e(이미 있음).  2) launch 인자는 고정 목록이 아니라 launch가 선언한 기본값에서 읽는다.
  3) 기본값 시험에 'launch 파일 바이트가 기준과 같음'을 더했고, 두 launch를 같은 인자로 비교한다.
  4) 켬 시험에 'lifecycle_policy에 checkpoint 관련 처리가 없음'을 더했다. 원본의 단언(가드 수 동일, guards 미사용, 명령 인자)은 유지.

launch setup()을 실제 LaunchContext로 해석(노드 실행 없음). 실행: python3 -s -B test_checkpoint_launch_v3e.py <대상 candidate>
"""
import importlib.util
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
CAND = Path(sys.argv.pop(1)).resolve() if len(sys.argv) > 1 and not sys.argv[1].startswith('-') else None
import test_map_checkpoint as fx                                      # noqa: E402

CAND = CAND or fx.CAND
BASE = fx.BASE
CONFIG = fx.REPO / 'capstone_ws/src/limo_capstone/config'


def load(root, alias):
    sys.path.insert(0, str(root / 'launch'))
    try:
        spec = importlib.util.spec_from_file_location(alias, root / 'launch/d5_central.launch.py')
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod
    finally:
        sys.path.remove(str(root / 'launch'))


class LaunchTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.new, cls.old = load(CAND, 'ckpt_launch'), load(BASE, 'base_launch')

    def run_setup(self, mod, **over):
        from launch import LaunchContext
        from launch.actions import DeclareLaunchArgument
        ctx = LaunchContext()
        for action in mod.generate_launch_description().entities:
            if isinstance(action, DeclareLaunchArgument):
                ctx.launch_configurations[action.name] = ''.join(s.text for s in action.default_value)
        run_dir = fx.tmpdir('ckpt_launch_')
        args = {'nav2': 'false', 'run_dir': str(run_dir), 'ipc': str(run_dir / 's'), 'capstone_config': str(CONFIG),
                'safety_profile': 'gazebo'}
        args.update(over)
        ctx.launch_configurations.update(args)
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
        self.assertEqual((CAND / 'launch/d5_central.launch.py').read_bytes(), (BASE / 'launch/d5_central.launch.py').read_bytes())
        old, d0 = self.run_setup(self.old)
        new, d1 = self.run_setup(self.new)
        self.assertEqual(self.normalized(old, d0, BASE), self.normalized(new, d1, CAND))

    def test_enabled_adds_one_unguarded_process(self):
        off, d0 = self.run_setup(self.new)
        on, d1 = self.run_setup(self.new, checkpoint='true')
        a, b = self.normalized(off, d0, CAND), self.normalized(on, d1, CAND)
        extra = [x for x in b if x[0] == 'Exec' and any('map_checkpoint_node.py' in s for s in x[1])]
        self.assertEqual(len(extra), 1)
        self.assertEqual([x for x in b if x not in extra], a)
        self.assertEqual(sum(x == ('Guard',) for x in a), sum(x == ('Guard',) for x in b))
        cmd = extra[0][1]
        self.assertIn('checkpoint_dir:=<RUN>/checkpoints', cmd)
        self.assertIn('period_s:=30.0', cmd)
        self.assertIn('use_sim_time:=true', cmd)
        src = (CAND / 'launch/d5_central.launch.py').read_text()
        self.assertNotIn('guards.append(checkpoint', src)
        block = src[src.index('# [Claude-05 지도 체크포인트 A안]'):src.index("    if get('nav2') == 'true':")]
        self.assertNotIn('guards', block)
        self.assertNotIn('checkpoint', (CAND / 'launch/lifecycle_policy.py').read_text())   # 수명 정책이 저장 노드를 감시하지 않음

    def test_rejections(self):
        for over in ({'checkpoint': 'yes'}, {'checkpoint': 'true', 'checkpoint_period_s': '2'},
                     {'checkpoint_dir': '/var/tmp/x'}, {'checkpoint_period_s': '10'}):
            with self.assertRaises(ValueError, msg=over):
                self.run_setup(self.new, **over)

    def test_saved_map_mode_rejected(self):
        d = fx.tmpdir('ckpt_map_')
        (d / 'map.yaml').write_text('image: map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\nnegate: 0\n'
                                    'occupied_thresh: 0.65\nfree_thresh: 0.196\n')
        with self.assertRaises(ValueError) as cm:
            self.run_setup(self.new, mode='gazebo_navigation', map_yaml=str(d / 'map.yaml'), checkpoint='true')
        self.assertIn('체크포인트', str(cm.exception))


if __name__ == '__main__':
    unittest.main(verbosity=2)
