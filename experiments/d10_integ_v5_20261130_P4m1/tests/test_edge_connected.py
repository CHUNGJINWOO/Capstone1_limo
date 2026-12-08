"""Agent가 Fleet에 보고하는 Edge 연결 판정 단위 시험(ROS 노드·DDS 없음, ROS 환경 source만 필요).
실행: python3 -s -B tests/test_edge_connected.py
기준은 Central 게이트(goal_gate_node)의 판정과 같다: 링크가 연결이고, 하트비트 나이가 숫자이며 0.5 s 미만. 시한은 바꾸지 않는다."""
import sys
import threading
import time
import unittest
from pathlib import Path

EXP = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(EXP / 'candidate/fleet_control/agent/limo_robot_agent'))

from limo_robot_agent import distributed_adapter as da      # noqa: E402

ABSENT = object()


def connected(age, link=True):
    node = object.__new__(da.DistributedAgent)
    node.lock, node.active = threading.Lock(), None
    now = time.monotonic()
    binder = {} if age is ABSENT else {'edge_heartbeat_age_s': age}
    node.samples = {'edge': (now, {'link_connected': link, 'binder': binder, 'safety': {}}),
                    'central': (now, {'edge_session': ['s', 1], 'edge_boot_id': 'b', 'age_ms': {}})}
    return node.snapshot()['distributed']['edge']['connected']


class EdgeConnected(unittest.TestCase):
    def test_freshest_heartbeat_is_connected(self):
        for age in (0.0, 0, -0.0):                    # 정확히 0인 가장 신선한 값(-0.0은 수로서 0이다)
            self.assertIs(connected(age), True, repr(age))

    def test_below_limit_is_connected(self):
        for age in (0.001, 0.02, 0.499):
            self.assertIs(connected(age), True, age)

    def test_limit_and_older_are_disconnected(self):
        for age in (0.5, 0.501, 5.0):
            self.assertIs(connected(age), False, age)

    def test_missing_or_non_number_is_disconnected(self):
        for age in (None, ABSENT, '0.0', '', [0.0], True, False):
            self.assertIs(connected(age), False, repr(age))

    def test_negative_is_disconnected(self):
        for age in (-0.001, -0.5, -1, -1000.0):
            self.assertIs(connected(age), False, age)

    def test_non_finite_is_disconnected(self):
        for age in (float('nan'), float('inf'), float('-inf')):
            self.assertIs(connected(age), False, repr(age))

    def test_link_down_is_disconnected_even_when_fresh(self):
        for link in (False, None, 'true'):
            self.assertIs(connected(0.0, link=link), False, repr(link))


if __name__ == '__main__':
    unittest.main(verbosity=1)
