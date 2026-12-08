"""P0 후보 도구의 오프라인 단위 시험(ROS 노드 없음): 탐색 일시정지 판정, 매개변수 단계 생성, V3e O6 값 대조, 접촉 자료 사본,
접촉 사건 계산, STALL 요약, z1 기록에 대한 분석기 확인(읽기만).
실행: source /opt/ros/humble/setup.bash 후 python3 -s -B stall/tests/test_ab_tools.py
"""
import ast
import json
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
STALL = HERE.parent
REPO = HERE.parents[3]
sys.path[:0] = [str(STALL / 'candidate'), str(STALL / 'tools'), str(STALL / 'analysis')]

import ab_judge                                                      # noqa: E402
import ab_metrics                                                    # noqa: E402
import explore_safety_pause as pause                                 # noqa: E402
import make_contact_assets as assets                                 # noqa: E402
import make_v1_sim_params as params                                  # noqa: E402

PKG = REPO / 'capstone_ws/src/limo_capstone'
BASE = PKG / 'config/integrated_nav2_lidar_only_slow_params.yaml'
V3E = REPO / 'experiments/d5_integ_v3e_20261130_S7c5/candidate/launch/d5_central.launch.py'


class PauseLogicTest(unittest.TestCase):
    def feed(self, logic, *states):
        sent = 0
        for s in states:
            logic.on_status(json.dumps({'state': s}))
            while logic.next_publish():
                sent += 1
        return sent

    def test_pause_once_per_block_and_never_resume(self):
        p = pause.PauseLogic()
        self.assertEqual(self.feed(p, 'INITIALIZING', 'NORMAL', 'STALL_PENDING', 'NORMAL'), 0)
        self.assertEqual(self.feed(p, 'STALL_LATCHED', 'STALL_LATCHED', 'STALL_LATCHED'), pause.REPEATS)
        self.assertEqual(self.feed(p, 'INITIALIZING', 'NORMAL'), 0)              # 해제 뒤 아무것도 보내지 않는다
        self.assertEqual(self.feed(p, 'FAILSAFE_ICP_DEGRADED', 'FAILSAFE_SENSOR_TIMEOUT'), 2 * pause.REPEATS)
        self.assertEqual(p.pauses, 3)

    def test_garbage_ignored(self):
        p = pause.PauseLogic()
        for text in ('', '{', '[]', '{"x": 1}'):
            p.on_status(text)
        self.assertEqual((p.pauses, p.next_publish()), (0, False))

    def test_source_publishes_only_false(self):
        tree = ast.parse((STALL / 'candidate/explore_safety_pause.py').read_text())
        values = [ast.unparse(n.keywords[0].value) for n in ast.walk(tree)
                  if isinstance(n, ast.Call) and ast.unparse(n.func) == 'Bool']
        self.assertEqual(values, ['False'])
        publishers = [ast.unparse(n.args[1]) for n in ast.walk(tree)
                      if isinstance(n, ast.Call) and ast.unparse(n.func).endswith('create_publisher')]
        self.assertEqual(publishers, ["'explore/resume'"])
        docstrings = {id(n.body[0].value) for n in ast.walk(tree)
                      if isinstance(n, (ast.Module, ast.ClassDef, ast.FunctionDef)) and n.body and isinstance(n.body[0], ast.Expr)
                      and isinstance(n.body[0].value, ast.Constant)}
        code = [n.value for n in ast.walk(tree) if isinstance(n, ast.Constant) and isinstance(n.value, str) and id(n) not in docstrings]
        code += [ast.unparse(n.func) for n in ast.walk(tree) if isinstance(n, ast.Call)]
        for word in ('cmd_vel', 'reset_latch', 'create_client', 'ActionClient'):
            self.assertFalse([c for c in code if word in c], word)


def v3e_o6():
    """V3e launch 소스에서 nav_profile == 'o6' 블록이 넣는 값을 읽는다(실행 없이 AST)."""
    for node in ast.walk(ast.parse(V3E.read_text())):
        if isinstance(node, ast.If) and ast.unparse(node.test) == "nav_profile == 'o6'":
            progress = follow = None
            for stmt in node.body:
                if isinstance(stmt, ast.Assign) and ast.unparse(stmt.targets[0]) == "c['progress_checker']":
                    progress = ast.literal_eval(stmt.value)
                if isinstance(stmt, ast.Expr) and 'FollowPath' in ast.unparse(stmt):
                    follow = {k.arg: ast.literal_eval(k.value) for k in stmt.value.keywords}
            return progress, follow
    raise AssertionError('o6 블록 없음')


class ParamStageTest(unittest.TestCase):
    def load(self, name):
        return yaml.safe_load((STALL / 'candidate/params' / name).read_text())

    def test_a_is_source(self):
        self.assertEqual(self.load('A_base.yaml'), yaml.safe_load(BASE.read_text()))

    def test_b_equals_v3e_o6_values_and_changes_nothing_else(self):
        a, b = self.load('A_base.yaml'), self.load('B_o6.yaml')
        progress, follow = v3e_o6()
        c = b['controller_server']['ros__parameters']
        self.assertEqual(c['progress_checker'], progress)
        for k, v in follow.items():
            self.assertEqual(c['FollowPath'][k], v)
        c['progress_checker'] = a['controller_server']['ros__parameters']['progress_checker']
        for k in follow:
            fa = a['controller_server']['ros__parameters']['FollowPath']
            if k in fa:
                c['FollowPath'][k] = fa[k]
            else:
                del c['FollowPath'][k]
        self.assertEqual(a, b)

    def test_c_only_radius(self):
        b, c = self.load('B_o6.yaml'), self.load('C_o6_r020.yaml')
        for cm in ('local_costmap', 'global_costmap'):
            self.assertEqual(c[cm][cm]['ros__parameters']['robot_radius'], 0.20)
            c[cm][cm]['ros__parameters']['robot_radius'] = 0.18
        self.assertEqual(b, c)

    def test_safety_values_untouched_and_guards(self):
        cfg = yaml.safe_load(BASE.read_text())
        with self.assertRaises(ValueError):
            params.apply(cfg, 0.19, False)                                    # 외접 반경보다 작은 값 거부
        small = yaml.safe_load(BASE.read_text())
        small['local_costmap']['local_costmap']['ros__parameters']['robot_radius'] = 0.25
        with self.assertRaises(ValueError):
            params.apply(small, 0.20, False)                                  # 반경 축소 거부
        for name in ('B_o6.yaml', 'C_o6_r020.yaml'):
            p = self.load(name)['controller_server']['ros__parameters']
            self.assertFalse(p['FollowPath']['use_collision_detection'])      # 기각 기록 유지(켜지 않음)
            self.assertFalse(p['FollowPath']['allow_reversing'])


class AssetTest(unittest.TestCase):
    def test_only_additions(self):
        model = (PKG / 'models/limo_eval_diff/model.sdf').read_text()
        world = (PKG / 'worlds/lounge_evaluation_world.sdf').read_text()
        new_model = (STALL / 'candidate/assets/limo_eval_diff_contact.sdf').read_text()
        new_world = (STALL / 'candidate/assets/lounge_contact_world.sdf').read_text()
        self.assertEqual(assets.add_sensors(model)[0], new_model)
        self.assertEqual(assets.add_plugin(world), new_world)
        import xml.etree.ElementTree as ET
        old, new = ET.fromstring(model), ET.fromstring(new_model)
        sensors = [s for s in new.iter('sensor') if s.get('type') == 'contact']
        self.assertEqual(len(sensors), len(list(old.iter('collision'))))
        for link in new.iter('link'):
            names = {c.get('name') for c in link.findall('collision')}
            for s in link.findall('sensor'):
                if s.get('type') == 'contact':
                    self.assertIn(s.findtext('contact/collision'), names)
        for tag in ('inertial', 'joint', 'plugin'):                  # 물리·구동 요소는 그대로
            self.assertEqual([ET.tostring(e).strip() for e in old.iter(tag)], [ET.tostring(e).strip() for e in new.iter(tag)])
        self.assertEqual([ET.tostring(e).strip() for e in old.iter('collision')],
                         [ET.tostring(e).strip() for e in new.iter('collision') if e.get('name')])


class MetricsTest(unittest.TestCase):
    def test_contact_episodes(self):
        g = 'ground_plane::link::ground_coll'
        r = 'limo::front_right_wheel_link::fr_wheel_collision'
        leg = 'lounge_table_0::table_link::leg1_col'
        samples = [(0.0, r, g), (1.0, r, leg), (1.2, leg, r), (2.0, r, leg), (2.0, r, 'limo::a::b'), (3.0, 'x::y', 'z::w')]
        episodes, ground = ab_metrics.contact_episodes(samples)
        self.assertEqual((len(episodes), ground), (2, 1))
        self.assertEqual((episodes[0]['start'], episodes[0]['end'], episodes[0]['samples']), (1.0, 1.2, 2))
        self.assertEqual(ab_metrics.contact_episodes([])[1], 0)

    def test_stall_summary(self):
        s = ab_metrics.stall_summary([(1, 'NORMAL'), (2, 'STALL_PENDING'), (3, 'NORMAL'), (4, 'STALL_PENDING'),
                                      (5, 'STALL_LATCHED'), (6, 'STALL_LATCHED'), (7, 'NORMAL'), (8, 'STALL_LATCHED')])
        self.assertEqual((s['latch_entries'], s['first_latch_sim_s'], s['pending_entries']), (2, 5, 2))

    def test_clearance_detects_known_contact(self):
        """z1의 래치 자세(월드)는 의자 다리와 거의 닿아 있고, 방 가운데 자세는 멀다."""
        near = ab_metrics.clearance([(24.9, -1.782, 2.278, 4.496)], REPO)
        far = ab_metrics.clearance([(1.0, -1.1, -0.6, 1.5708)], REPO)
        self.assertLess(near['min_clearance_m'], 0.01, near)
        self.assertGreater(far['min_clearance_m'], 0.15, far)

    def test_reads_z1_bag(self):
        run = REPO / 'experiments/d6_edge_nodrive_20261129_N4d2/logs/z1'
        data = ab_metrics.read_run(run)
        s = ab_metrics.stall_summary(data['stall'])
        self.assertEqual(s['latch_entries'], 1)
        self.assertAlmostEqual(s['first_latch_sim_s'], 24.94, delta=0.15)
        self.assertEqual(ab_metrics.contact_episodes(data['contacts']), ([], 0))   # z1에는 접촉 토픽이 없다 → UNCERTAIN
        self.assertGreater(len(data['map']), 100)


class LivenessTest(unittest.TestCase):
    def sample(self, t0=0.0, gap_at=None, extra=()):
        g = 'ground_plane::link::ground_coll'
        out = []
        for k in range(int(ab_metrics.WINDOW_S * 5) + 1):
            t = t0 + k * 0.2
            for w in ab_metrics.WHEELS:
                if gap_at and w == gap_at[0] and gap_at[1] <= t <= gap_at[2]:
                    continue
                out.append((t, 'limo::x::' + w, g))
        return out + list(extra)

    def test_ground_liveness_needs_every_wheel_throughout(self):
        self.assertTrue(ab_metrics.ground_liveness(self.sample(), 0, 120)['alive'])
        gap = ab_metrics.ground_liveness(self.sample(gap_at=('fr_wheel_collision', 50, 52)), 0, 120)
        self.assertFalse(gap['alive'])
        self.assertGreater(gap['max_gap_s']['fr_wheel_collision'], 1.0)
        stopped = [s for s in self.sample() if s[0] < 60]
        self.assertFalse(ab_metrics.ground_liveness(stopped, 0, 120)['alive'])        # 중간에 멈춘 센서
        self.assertFalse(ab_metrics.ground_liveness([], 0, 120)['alive'])

    def test_window_uncertain_when_incomplete(self):
        data = {'clock': [(0, 0.0), (1, 100.0)], 'contacts': self.sample(), 'stall': [], 'map': [(10, 5.0)]}
        w = ab_metrics.window_metrics(data, 0.0)
        self.assertEqual((w['complete'], w['contact']['status'], w['contact']['episodes'], w['area_m2_at_end_of_window']),
                         (False, 'UNCERTAIN', None, None))

class JudgeTest(unittest.TestCase):
    """ab_judge: 계획과 정확히 맞는 자료만 판정하고, 하나라도 어긋나면 HOLD(종료값 2). 조건을 하나씩 바꾼다."""

    def setUp(self):
        self.root = Path(tempfile.mkdtemp(prefix='ab_judge_'))
        freeze = {'inputs': {s: {'limo_v1_sim.launch.py': 'a' * 64, 'params/%s.yaml' % s: ('b' if s == 'A' else 'c') * 64} for s in 'AB'},
                  'installed_sha256_of_list': __import__('hashlib').sha256(b'installed\n').hexdigest()}
        self.freeze = self.root / 'freeze.json'
        self.freeze.write_text(json.dumps(freeze))
        self.batches = [self.batch('ab1', ('A', 'B', 'B', 'A')), self.batch('ab2', ('A', 'B'))]

    def metrics(self, name):
        return {'run': name, 'topic_counts': {'/clock': 10, '/stall_detector/status_json': 5}, 'run_finished': True,
                'died_before_stop': [], 'rtf': 0.9,
                'window': {'complete': True, 'contact': {'status': 'MEASURED', 'episodes': 0}, 'stall': {'latch_entries': 0},
                           'area_m2_at_end_of_window': 40.0}}

    def params(self, stage):
        pc = {'plugin': 'nav2_controller::SimpleProgressChecker', 'required_movement_radius': 0.12}
        if stage == 'B':
            pc = {'plugin': 'nav2_controller::PoseProgressChecker', 'required_movement_radius': 0.12, 'required_movement_angle': 0.5}
        return yaml.safe_dump({'/controller_server': {'ros__parameters': {'progress_checker': pc, 'FollowPath': {
            'use_rotate_to_heading': stage == 'B', 'rotate_to_heading_min_angle': 0.785}}}})

    def batch(self, bid, stages):
        folder = self.root / bid
        folder.mkdir()
        (folder / 'batch.txt').write_text('batch=%s stages=%s dur=180 start=x\n' % (bid, ' '.join(stages)))
        for i, s in enumerate(stages, 1):
            run = folder / ('r%d_%s' % (i, s))
            run.mkdir()
            (run / 'metrics.json').write_text(json.dumps(self.metrics(run.name)))
            (run / 'inputs.sha256').write_text(''.join('%s  %s\n' % (h, n) for n, h in
                                                       json.loads(self.freeze.read_text())['inputs'][s].items()))
            (run / 'installed.sha256').write_text('installed\n')
            (run / 'controller_params.yaml').write_text(self.params(s))
        return folder

    def change(self, run, fn):
        path = self.batches[run[0]] / run[1] / 'metrics.json'
        m = json.loads(path.read_text())
        fn(m)
        path.write_text(json.dumps(m))

    def result(self, batches=None):
        r = subprocess.run([sys.executable, '-s', '-B', str(STALL / 'tools/ab_judge.py'), str(self.freeze),
                            *map(str, self.batches if batches is None else batches)], capture_output=True, text=True, timeout=30)
        out = json.loads(r.stdout)
        self.assertEqual(r.returncode, {'DIRECTION_B_BETTER': 0, 'NOT_BETTER': 1, 'HOLD': 2, 'ERROR': 3}[out['verdict']], r.stdout)
        return out

    def expect(self, verdict, mutate):
        self.setUp()
        mutate()
        out = self.result()
        self.assertEqual(out['verdict'], verdict, json.dumps(out, ensure_ascii=False)[:600])
        if verdict != 'DIRECTION_B_BETTER':
            self.assertNotEqual(out['verdict'], 'DIRECTION_B_BETTER')
        return out

    def test_controls(self):
        self.assertEqual(self.result()['verdict'], 'DIRECTION_B_BETTER')
        for key, fn in (('contact', lambda m: m['window']['contact'].update(episodes=2)),
                        ('latch', lambda m: m['window']['stall'].update(latch_entries=1))):
            self.expect('NOT_BETTER', lambda fn=fn: self.change((0, 'r2_B'), fn))
        self.expect('NOT_BETTER', lambda: [self.change(r, lambda m: m['window'].update(area_m2_at_end_of_window=30.0))
                                           for r in ((0, 'r2_B'), (0, 'r3_B'), (1, 'r2_B'))])

    def test_each_bad_value_holds(self):
        run = (0, 'r2_B')
        cases = [lambda m: m['window']['stall'].update(latch_entries=None), lambda m: m['window']['stall'].pop('latch_entries'),
                 lambda m: m['window']['contact'].update(episodes=None), lambda m: m['window']['contact'].update(episodes=-1),
                 lambda m: m['window']['contact'].update(episodes=True), lambda m: m['window']['contact'].update(episodes='0'),
                 lambda m: m['window']['contact'].update(status='UNCERTAIN', episodes=None),
                 lambda m: m['window']['contact'].update(status='OK'), lambda m: m['window']['stall'].update(latch_entries=0.5),
                 lambda m: m.update(rtf=float('nan')), lambda m: m.update(rtf=float('inf')), lambda m: m.update(rtf=0),
                 lambda m: m.update(rtf=None), lambda m: m.update(rtf=0.5),
                 lambda m: m['window'].update(area_m2_at_end_of_window=float('nan')),
                 lambda m: m['window'].update(area_m2_at_end_of_window=-1.0), lambda m: m['window'].update(area_m2_at_end_of_window=None),
                 lambda m: m['window'].pop('complete'), lambda m: m['window'].update(complete='yes'),
                 lambda m: m['window'].update(complete=False), lambda m: m.pop('died_before_stop'),
                 lambda m: m.update(died_before_stop=None), lambda m: m.update(died_before_stop=['x died']),
                 lambda m: m.pop('topic_counts'), lambda m: m.update(topic_counts={'/clock': -1}),
                 lambda m: m.update(topic_counts={}), lambda m: m.pop('run_finished'), lambda m: m.update(run_finished=False),
                 lambda m: m.update(run='r1_A')]
        for i, fn in enumerate(cases):
            with self.subTest(case=i):
                self.expect('HOLD', lambda fn=fn: self.change(run, fn))
        self.expect('HOLD', lambda: [self.change(r, lambda m: m.update(rtf=float('nan'))) for r in
                                     ((0, 'r1_A'), (0, 'r2_B'), (0, 'r3_B'), (0, 'r4_A'), (1, 'r1_A'), (1, 'r2_B'))])
        self.expect('HOLD', lambda: [self.change(r, lambda m: m.update(rtf=0.75)) for r in ((0, 'r2_B'), (0, 'r3_B'), (1, 'r2_B'))])

    def test_files_and_plan_mismatch_hold(self):
        run = lambda b, r: self.batches[b] / r
        cases = [
            lambda: (run(0, 'r2_B') / 'controller_params.yaml').unlink(),
            lambda: (run(0, 'r2_B') / 'controller_params.yaml').write_text(self.params('A')),
            lambda: (run(0, 'r1_A') / 'controller_params.yaml').write_text(self.params('A').replace('0.785', '1.0')),
            lambda: (run(0, 'r1_A') / 'controller_params.yaml').write_text('x: ['),
            lambda: (run(0, 'r2_B') / 'metrics.json').unlink(),
            lambda: (run(0, 'r2_B') / 'metrics.json').write_text('[]'),
            lambda: (run(0, 'r2_B') / 'inputs.sha256').write_text('0' * 64 + '  limo_v1_sim.launch.py\n'),
            lambda: (run(0, 'r2_B') / 'inputs.sha256').unlink(),
            lambda: (run(1, 'r1_A') / 'installed.sha256').write_text('other\n'),
            lambda: shutil.copytree(run(0, 'r2_B'), run(0, 'r5_B')),                      # 계획에 없는 추가 실행
            lambda: run(0, 'r2_B').rename(self.root / 'removed_failed_run'),               # 실패 실행을 뺌
            lambda: run(0, 'r2_B').rename(self.batches[0] / 'r2_C'),                       # 알 수 없는 단계
            lambda: (self.batches[0] / 'batch.txt').write_text('batch=ab1 stages=A B A B dur=180\n'),
            lambda: (self.batches[1] / 'batch.txt').write_text('batch=ab2 stages=A B dur=120\n'),
            lambda: (self.batches[1] / 'batch.txt').unlink()]
        for i, fn in enumerate(cases):
            with self.subTest(case=i):
                self.expect('HOLD', fn)
        self.setUp()
        for batches in ([self.batches[0]], [self.batches[0], self.batches[0]], [self.batches[1], self.batches[0]],
                        [self.batches[0], self.batches[1], self.batches[1]], [self.root / 'none', self.batches[1]]):
            self.assertEqual(self.result(batches)['verdict'], 'HOLD', batches)

    def test_empty_and_broken_inputs_never_pass(self):
        r = subprocess.run([sys.executable, '-s', '-B', str(STALL / 'tools/ab_judge.py')], capture_output=True, text=True)
        self.assertEqual(r.returncode, 2)
        self.freeze.write_text('{')
        self.assertEqual(self.result()['verdict'], 'ERROR')
        self.setUp()
        self.freeze.write_text('{}')
        self.assertIn(self.result()['verdict'], ('HOLD', 'ERROR'))

    def test_failed_and_no_data_counted_and_listed(self):
        out = self.expect('HOLD', lambda: self.change((0, 'r2_B'), lambda m: m.update(died_before_stop=['p'])))
        self.assertEqual((out['totals']['B']['failed'], len(out['rows'])), (1, 6))
        out = self.expect('HOLD', lambda: self.change((1, 'r1_A'), lambda m: m.update(topic_counts={})))
        self.assertEqual((out['totals']['A']['no_data'], len(out['rows'])), (1, 6))


if __name__ == '__main__':
    unittest.main(verbosity=2)
