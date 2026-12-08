"""[V3f 2026-11-30] 정렬된 종료(신호는 표시만, 노드 해제 → 컨텍스트 종료) 정적 시험. 게이트(Python)·시계 수신부(C++). ROS 없음.
실행 효과(정리 단계 충돌 감소)는 이 시험으로 증명하지 않는다 — 반복 가상망 실행 기록(d5_v3f_diag_*)이 근거다.
실행: python3 -s -B tests/test_v3f_ordered_shutdown.py"""
import ast
import re
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


class GateOrderedShutdown(unittest.TestCase):
    def test_signal_only_sets_flag_and_node_is_destroyed_before_context(self):
        src = (ROOT / 'candidate/gate/goal_gate_node.py').read_text()
        main = next(n for n in ast.parse(src).body if isinstance(n, ast.FunctionDef) and n.name == 'main')
        body = ast.unparse(main)
        self.assertIn('rclpy.init(signal_handler_options=SignalHandlerOptions.NO)', body)
        self.assertIn('signal.signal(signal.SIGINT, on_signal)', body)
        self.assertIn('signal.signal(signal.SIGTERM, on_signal)', body)
        self.assertIn("while rclpy.ok() and stop['signal'] is None", body)
        self.assertLess(body.index('node.destroy_node()'), body.index('rclpy.try_shutdown()'))
        self.assertNotIn('rclpy.spin(node)', body)


class ReceiverOrderedShutdown(unittest.TestCase):
    def test_default_handlers_removed_and_node_reset_before_shutdown(self):
        src = (ROOT / 'clock_ingest/src/clock_ingest_node.cpp').read_text()
        main = src[src.index('int main('):]
        self.assertIn('rclcpp::uninstall_signal_handlers();', main)
        self.assertIn('std::signal(SIGINT, on_stop_signal);', main)
        self.assertIn('std::signal(SIGTERM, on_stop_signal);', main)
        self.assertLess(main.index('node.reset();'), main.rindex('rclcpp::shutdown();'))
        self.assertNotIn('rclcpp::spin(node)', main)
        handler = re.search(r'void on_stop_signal\(int\) \{([^}]*)\}', src).group(1)
        self.assertEqual(handler.strip(), 'g_stop_signal = 1;')                     # 신호 처리기는 표시만(비동기 신호 안전)


if __name__ == '__main__':
    unittest.main(verbosity=2)
