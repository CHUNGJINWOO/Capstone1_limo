"""[Claude-05 2026-11-30] 체크포인트 노드 종료 경합: 종료 신호가 컨텍스트를 먼저 닫은 뒤의 RCLError만 정상 종료로 본다.

m5 Gazebo 실행에서 SIGINT 뒤 spin의 대기 집합 생성이 RCLError를 내 rc=1이 됐다. 컨텍스트가 살아 있을 때의 RCLError는 그대로 결함이다.
저장·확정 동작은 이 시험의 대상이 아니며 바뀌지 않는다(저장기 종료와 노드 해제가 두 경우 모두 불리는지만 본다). ROS 노드는 만들지 않는다.
"""
import sys
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'candidate' / 'central'))

from rclpy._rclpy_pybind11 import RCLError  # noqa: E402

import map_checkpoint_node as mod  # noqa: E402


class ShutdownRaceTest(unittest.TestCase):
    def test_rclerror_is_normal_only_after_context_closed(self):
        for context_alive in (False, True):
            node = mock.MagicMock()
            with mock.patch.object(mod, 'MapCheckpointNode', return_value=node), \
                    mock.patch.object(mod.rclpy, 'init'), mock.patch.object(mod.rclpy, 'try_shutdown'), \
                    mock.patch.object(mod.rclpy, 'ok', return_value=context_alive), \
                    mock.patch.object(mod.rclpy, 'spin', side_effect=RCLError('failed to initialize wait set')):
                if context_alive:
                    with self.assertRaises(RCLError):
                        mod.main()
                else:
                    mod.main()
            node.checkpointer.shutdown.assert_called_once()
            node.destroy_node.assert_called_once()


if __name__ == '__main__':
    unittest.main()
