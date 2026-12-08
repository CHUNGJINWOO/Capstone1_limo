"""체크포인트 노드가 rclpy Node의 읽기 전용 속성·내부 이름을 덮어쓰지 않는지 확인(정적 + 속성 목록 조회).

왜: P2c7 원본은 self.context에 값을 넣어 노드가 시작하지 못했다. 단위 시험 41건은 노드를 만들지 않아 놓쳤다(isoA-175758).
실행(ROS source 뒤): python3 -s -B tests/test_node_attrs.py <후보 폴더>   (기본 candidate_fix1)
"""
import ast
import sys
import unittest
from pathlib import Path

CAND = Path(sys.argv.pop(1) if len(sys.argv) > 1 else Path(__file__).resolve().parents[1] / 'candidate_fix1').resolve()


class NodeAttributeTest(unittest.TestCase):
    def test_no_collision_with_rclpy_node(self):
        from rclpy.node import Node
        reserved = {name for name, value in vars(Node).items() if isinstance(value, property)}
        tree = ast.parse((CAND / 'central/map_checkpoint_node.py').read_text())
        cls = next(n for n in ast.walk(tree) if isinstance(n, ast.ClassDef) and n.name == 'MapCheckpointNode')
        assigned = {t.attr for node in ast.walk(cls) if isinstance(node, (ast.Assign, ast.AnnAssign, ast.AugAssign))
                    for t in (node.targets if isinstance(node, ast.Assign) else [node.target])
                    if isinstance(t, ast.Attribute) and getattr(t.value, 'id', '') == 'self'}
        self.assertIn('context', reserved)
        self.assertEqual(assigned & (reserved | {'_context', '_handle', '_clients', '_subscriptions', '_timers', '_publishers'}), set(),
                         assigned)


if __name__ == '__main__':
    unittest.main(verbosity=2)
