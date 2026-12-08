"""[D8] V3e의 강화된 Edge 하트비트 나이 검사를 동작으로 확인한다(문구가 아니라 결과). 소켓·ROS 없음."""
import math
import threading
import time
import unittest

import test_d5_proposal_merged as proposal                      # rclpy 껍데기와 Agent 모듈 경로를 준비한다

da = proposal.da
ABSENT = object()


class HeartbeatBoundary(unittest.TestCase):
    def connected(self, age, link=True):
        node = object.__new__(da.DistributedAgent)
        node.__dict__.update(lock=threading.RLock(), active=None)
        binder = {} if age is ABSENT else {'edge_heartbeat_age_s': age}
        now = time.monotonic()
        node.samples = {'gate': (now, {'central_session': 'c', 'map': {}, 'localization': {}}),
                        'central': (now, {'edge_session': ['es', 1], 'edge_boot_id': 'b', 'age_ms': {}}),
                        'edge': (now, {'link_connected': link, 'binder': binder, 'safety': {}})}
        return node.snapshot()['distributed']['edge']['connected']

    def test_only_a_number_from_zero_to_below_half_a_second_is_connected(self):
        for age in (0.0, 0, 0.001, 0.49999):
            self.assertIs(self.connected(age), True, repr(age))
        for age in (0.5, 0.50001, 9, -0.001, -1, math.nan, math.inf, -math.inf, True, False, None, '0.1', [0.1], ABSENT):
            self.assertIs(self.connected(age), False, repr(age))

    def test_link_flag_is_also_required(self):
        for link in (False, None, 1, 'true'):
            self.assertIs(self.connected(0.0, link=link), False, repr(link))


if __name__ == '__main__':
    unittest.main()
