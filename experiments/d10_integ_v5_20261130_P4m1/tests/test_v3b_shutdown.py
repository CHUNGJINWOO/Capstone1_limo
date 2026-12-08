"""[V3b 2026-11-30] 정리 단계 수정의 단위 시험(ROS 통신 없음).
1) Safety Gate 후보 사본은 r12 원본과 **main()·import 외에는 같다**(안전 판정 무변경).
2) 네 노드의 _shutdown_race: 컨텍스트가 닫혔을 때의 RCLError만 정상 종료, 살아 있으면 다시 올린다. 다른 예외는 삼키지 않는다.
3) launch: nav2:=true에서 Nav2는 TF 대기 프로세스가 0으로 끝날 때만 포함된다(직접 포함 없음).
4) fdaudit 점검: 최소 관측 창 1.0 s를 요구한다.
실행(ROS source 뒤): python3 -s -B tests/test_v3b_shutdown.py"""
import ast
import difflib
import sys
import types
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
R12 = ROOT.parent / 'safety_chain_fix_20261113/candidate_gate_r12/nodes/stall_detector_node.py'
NODES = ['candidate/safety/stall_detector_node.py', 'candidate/central/depth_delivery.py', 'candidate/gate/goal_gate_node.py',
         'candidate/edge_link/edge_clock_reporter.py', 'candidate/central/central_ingress.py', 'candidate/gate/watchdog_bridge.py']   # [V3c] +2


def helper(path):
    """파일의 _shutdown_race를 가짜 rclpy·RCLError로 꺼내 실행한다."""
    tree = ast.parse((ROOT / path).read_text())
    fn = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == '_shutdown_race')
    state = {'ok': True}

    class RCLError(Exception):
        pass
    env = {'RCLError': RCLError, 'rclpy': types.SimpleNamespace(ok=lambda: state['ok'])}
    exec(compile(ast.Module(body=[fn], type_ignores=[]), path, 'exec'), env)
    return env['_shutdown_race'], RCLError, state


class SafetyGateCopy(unittest.TestCase):
    def test_only_shutdown_path_differs_from_r12(self):
        old, new = R12.read_text().splitlines(), (ROOT / NODES[0]).read_text().splitlines()
        changed = [l for l in difflib.unified_diff(old, new, lineterm='', n=0) if l[:1] in '+-' and l[:3] not in ('+++', '---')]
        allowed = ('ExternalShutdownException', 'RCLError', '_shutdown_race', 'try_shutdown', 'rclpy.shutdown()', 'except KeyboardInterrupt',
                   'pass', 'raise', 'not rclpy.ok()', '"""', 'return isinstance', 'if not _shutdown_race', '')
        bad = [l for l in changed if not any(a in l for a in allowed) and l.strip() not in ('+', '-')]
        self.assertEqual(bad, [], bad[:5])
        tree = ast.parse((ROOT / NODES[0]).read_text())
        main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
        src = ast.unparse(main)
        self.assertIn('ExternalShutdownException', src)
        self.assertIn('rclpy.try_shutdown()', src)
        self.assertNotIn('rclpy.shutdown()', src)


class ShutdownRace(unittest.TestCase):
    def test_every_node_rule(self):
        for path in NODES:
            race, RCLError, state = helper(path)
            state['ok'] = False
            self.assertTrue(race(RCLError('context invalid')), path)          # 종료 뒤: 정상 종료
            state['ok'] = True
            self.assertFalse(race(RCLError('real failure')), path)            # 살아 있는 컨텍스트: 결함
            state['ok'] = False
            self.assertFalse(race(ValueError('x')), path)                     # 다른 예외는 아니다
            src = (ROOT / path).read_text()
            self.assertIn('if not _shutdown_race(exc):\n            raise', src, path)


class Nav2AfterTf(unittest.TestCase):
    def test_nav2_is_only_included_after_tf_waiter_succeeds(self):
        src = (ROOT / 'candidate/launch/d5_central.launch.py').read_text()
        self.assertIn("'wait_for_tf.py'), 'odom', 'base_footprint'", src)
        self.assertIn('[nav2_group] if tf_ready.is_file() else []', src)          # [V3c] 준비 파일로 판단(종료값 아님)
        self.assertEqual(src.count("'launch', 'navigation_launch.py')"), 1)           # 실제 포함은 한 곳(주석 제외)
        self.assertNotIn('actions.append(GroupAction(actions=remaps', src)
        sys.path.insert(0, str(ROOT / 'candidate/launch'))
        import lifecycle_policy as LP
        self.assertEqual(LP.classify(['python3', '-s', '-B', '/x/candidate/launch/wait_for_tf.py', 'odom', 'base_footprint']), 'other')


class DepthDeliveryStaysUp(unittest.TestCase):
    def test_fatal_reason_is_reported_not_exited(self):
        src = (ROOT / 'candidate/central/depth_delivery.py').read_text()
        self.assertNotIn('while rclpy.ok() and node.reason is None', src)
        self.assertNotIn('return 3 if node.reason', src)
        self.assertIn("'ready': ready, 'reason': code", src)                    # ready=false 보고는 그대로


class InspectionWindow(unittest.TestCase):
    def test_minimum_window_is_required(self):
        src = (ROOT / 'tests/vnet/clock_scenario.py').read_text()
        self.assertIn('INSPECTION_QUIET_MIN_S = 1.0', src)
        self.assertIn('window >= INSPECTION_QUIET_MIN_S', src)
        sys.path.insert(0, str(ROOT / 'tests/vnet'))
        import clock_evidence
        rows = [(100.0 + i * 0.05, 0.0, 0.0) for i in range(30)]
        self.assertEqual(clock_evidence.coverage_problem(rows, 101.0, 100.99), 'BAD_WINDOW')   # 음수 창은 여전히 실패


if __name__ == '__main__':
    unittest.main(verbosity=2)
