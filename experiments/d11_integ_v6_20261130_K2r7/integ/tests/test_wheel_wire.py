"""[12-01] 바퀴 odometry 링크 채널(정지 확인 선택 옵션)의 형식 확인(ROS 없음). 사용: python3 -s -B integ/tests/test_wheel_wire.py [루트]"""
import sys
import unittest
from pathlib import Path

ROOT = Path(sys.argv.pop(1)).resolve() if len(sys.argv) > 1 and Path(sys.argv[1]).is_dir() else Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'candidate' / 'edge_link'))
import d5_wire as w                                                     # noqa: E402


class WheelChannel(unittest.TestCase):
    def test_upstream_only_and_tables_complete(self):
        self.assertIn(w.WHEEL_ODOM, w.UPSTREAM)
        self.assertNotIn(w.WHEEL_ODOM, w.DOWNSTREAM)                    # 노트북에서 LIMO 방향으로는 보낼 수 없다
        self.assertEqual(len(set(w.NAMES)), len(w.NAMES))
        for ch in w.NAMES:
            self.assertIn(ch, w.MAX_BYTES, w.NAMES[ch])
            self.assertIn(ch, w.DEPTH, w.NAMES[ch])
        self.assertEqual(sorted(w.PRIORITY), sorted(ch for ch in w.NAMES if ch in w.PRIORITY))
        self.assertIn(w.WHEEL_ODOM, w.PRIORITY)

    def test_defaults_keep_previous_source(self):
        gate = (ROOT / 'candidate/gate/goal_gate_node.py').read_text()
        launch = (ROOT / 'candidate/launch/d5_central.launch.py').read_text()
        net = (ROOT / 'candidate/edge_link/central_net.py').read_text()
        self.assertIn("declare_parameter('stationary_odom_topic', '/odom_nav2')", gate)
        self.assertIn("'stationary_odom_topic': '/odom_nav2'", launch)
        self.assertIn("'--wheel-odom-topic', default=''", net)
        self.assertIn('math.hypot(v.x, v.y) < 0.01 and abs(w.z) < 0.02', gate)     # 문턱 불변


if __name__ == '__main__':
    unittest.main()
