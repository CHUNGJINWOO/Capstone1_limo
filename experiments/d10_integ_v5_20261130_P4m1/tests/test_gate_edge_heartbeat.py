"""Central Gate와 Agent의 Edge 하트비트 연결 판정이 같은 계약인지 보는 단위 시험(ROS 노드·DDS 없음, ROS 환경 source만 필요).
실행: python3 -s -B tests/test_gate_edge_heartbeat.py   (게이트·Agent 수정이 모두 적용된 사본에서)
계약: 링크가 연결이고 나이가 숫자이며 0 <= 나이 < 0.5 s일 때만 연결. 시한은 바꾸지 않는다."""
import sys
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace

EXP = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(EXP / 'candidate/gate'), str(EXP / 'candidate/fleet_control/agent/limo_robot_agent')]

import goal_gate_node                                       # noqa: E402
from limo_robot_agent import distributed_adapter as da      # noqa: E402

ABSENT = object()
CONNECTED = (0.0, 0, -0.0, 0.001, 0.02, 0.499)
DISCONNECTED = (0.5, 0.501, 5.0, None, ABSENT, '0.0', '', [0.0], True, False,
                -0.001, -0.5, -1, -1000.0, float('nan'), float('inf'), float('-inf'))


def sample(age, link):
    binder = {} if age is ABSENT else {'edge_heartbeat_age_s': age}
    return {'link_connected': link, 'binder': binder, 'safety': {}}


def gate(age, link=True):
    n = object.__new__(goal_gate_node.GateNode)
    now = time.monotonic()
    n.central, n.central_rx, n.edge, n.edge_rx = None, now, sample(age, link), now
    n.map_grid, n.costmap, n.odom_rx, n.still_since = None, None, None, None
    n.localization = lambda: {'ok': False, 'reason': 'TEST', 'age_s': 1e9, 'pose': None}
    n.get_parameter = lambda name: SimpleNamespace(value=False)
    return n.state()['edge']['link']


def agent(age, link=True):
    n = object.__new__(da.DistributedAgent)
    n.lock, n.active = threading.Lock(), None
    now = time.monotonic()
    n.samples = {'edge': (now, sample(age, link)), 'central': (now, {'edge_session': ['s', 1], 'edge_boot_id': 'b', 'age_ms': {}})}
    return n.snapshot()['distributed']['edge']['connected']


class SameContract(unittest.TestCase):
    def test_valid_ages_connect_both(self):
        for age in CONNECTED:
            self.assertEqual((gate(age), agent(age)), (True, True), repr(age))

    def test_invalid_ages_disconnect_both_without_raising(self):
        for age in DISCONNECTED:
            self.assertEqual((gate(age), agent(age)), (False, False), repr(age))

    def test_link_down_disconnects_both(self):
        for link in (False, None, 'true'):
            self.assertEqual((gate(0.0, link), agent(0.0, link)), (False, False), repr(link))


if __name__ == '__main__':
    unittest.main(verbosity=1)
