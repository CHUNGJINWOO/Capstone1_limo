"""[필수 회귀] 실제 rclpy 노드 생성 시험 — 체크포인트 노드와 복구 검증 노드가 실제로 만들어지는가.

이 시험은 ROS 런타임(DDS 참가자 생성)이다. **별도 승인**을 받아 D5_ALLOW_ROS_RUNTIME=1을 준 경우에만, 격리 namespace에서 실행한다
(../run_ros_node_construct.sh). 승인 값이 없으면 SKIP이며, 회귀 실행기는 이를 통과가 아닌 INCOMPLETE로 보고한다.
slam_toolbox·게이트·map_saver는 띄우지 않는다.
"""
import os
import sys
import tempfile
import unittest
from pathlib import Path

CAND = Path(__file__).resolve().parents[3] / 'candidate_restore1'
sys.path.insert(0, str(CAND / 'central'))
ALLOWED = os.environ.get('D5_ALLOW_ROS_RUNTIME') == '1'


@unittest.skipUnless(ALLOWED, 'NOT_RUN: 추가 ROS 런타임은 별도 승인 필요(D5_ALLOW_ROS_RUNTIME=1)')
class RealNodeConstructTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import map_restore_core as restore
        problems = restore.isolation_problems(Path('/proc/net/dev').read_text(), Path('/proc/self/mountinfo').read_text(),
                                              dict(os.environ))
        if problems:                                                 # 승인이 있어도 격리가 아니면 노드를 만들지 않고 실패
            raise AssertionError('격리 조건 미충족: %s' % problems)
        import rclpy
        cls.rclpy = rclpy
        cls.root = tempfile.mkdtemp(prefix='ckpt_node_real_', dir=os.environ.get('D5_NODE_TEST_DIR'))
        rclpy.init(args=['--ros-args', '-p', 'checkpoint_dir:=' + cls.root, '-p',
                         'agent_package_dir:=' + str(CAND / 'fleet_control/agent/limo_robot_agent')])

    @classmethod
    def tearDownClass(cls):
        cls.rclpy.try_shutdown()

    def exercise(self, node, subscriptions):
        try:
            for _ in range(20):
                self.rclpy.spin_once(node, timeout_sec=0.05)
            self.assertTrue(subscriptions <= {s.topic_name for s in node.subscriptions},
                            [s.topic_name for s in node.subscriptions])
        finally:
            node.destroy_node()

    def test_checkpoint_node(self):
        import map_checkpoint_node as mod
        self.exercise(mod.MapCheckpointNode(), {'/map', '/d5/gate/status', '/slam_toolbox/graph_visualization'})

    def test_restore_node(self):
        import map_restore_node as mod
        node = mod.RestoreVerifyNode()
        self.assertEqual(node.get_namespace(), '/d5_restore')
        self.exercise(node, {'/d5_restore/map', '/d5_restore/slam_toolbox/graph_visualization'})


if __name__ == '__main__':
    unittest.main(verbosity=2)
