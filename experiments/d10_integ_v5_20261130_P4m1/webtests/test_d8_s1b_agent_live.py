"""[D8 S1b] Agent가 게이트의 map.live를 모드 보고로 옮기는 규칙. 소켓·ROS 없음."""
import threading
import time
import unittest

import test_d5_proposal_merged as proposal        # rclpy 껍데기와 Agent 모듈


class AgentLiveFlag(unittest.TestCase):
    """Agent는 게이트의 map.live가 불리언일 때만 모드로 옮긴다."""

    def slam(self, grid):
        node = object.__new__(proposal.da.DistributedAgent)
        node.__dict__.update(lock=threading.RLock(), active=None)
        now = time.monotonic()
        node.samples = {'gate': (now, {'central_session': 'c', 'map': grid, 'localization': {}}),
                        'central': (now, {'edge_session': ['es', 1], 'edge_boot_id': 'b', 'age_ms': {}}),
                        'edge': (now, {'link_connected': True, 'binder': {}, 'safety': {}})}
        return node.snapshot()['distributed']['central']['slam']

    def test_only_booleans_become_a_mode(self):
        self.assertEqual(self.slam({'map_id': 'm', 'live': True}), 'LIVE')
        self.assertEqual(self.slam({'map_id': 'm', 'live': False}), 'SAVED_MAP')
        for grid in ({'map_id': 'm'}, {'live': 'false'}, {'live': 'true'}, {'live': 1}, {'live': 0}, {'live': None}, {}, None):
            self.assertIsNone(self.slam(grid), grid)


if __name__ == '__main__':
    unittest.main()
