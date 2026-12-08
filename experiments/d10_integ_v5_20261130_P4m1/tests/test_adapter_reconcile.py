"""Fleet 어댑터 tick의 Central 침묵 정합성 판정(ROS 패키지 필요, 노드·통신은 만들지 않음).
실행: ROS를 source한 환경에서 PYTHONPATH에 후보 agent를 앞에 두고 python3 -s -B tests/test_adapter_reconcile.py
왜: r01에서 `sample()`의 반환값(경과 시간 s)을 수신 시각으로 읽어 모든 임무가 즉시 끝났다. 같은 결함의 회귀를 막는다."""
import sys
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'candidate/fleet_control/agent/limo_robot_agent'))
from limo_robot_agent.distributed_adapter import CENTRAL_SILENCE_S, DistributedAgent   # noqa: E402


class Pub:
    def __init__(self):
        self.sent = []

    def publish(self, m):
        self.sent.append(m.data)


def agent(gate_age_s, session='c1'):
    """gate_age_s: Central 게이트 상태를 마지막으로 받은 뒤의 시간[s]. None = 받은 적 없음."""
    acks = []
    n = SimpleNamespace(lock=threading.RLock(), core=None, ops=[], events=[], cancel_acks=[], ka_count=0, owner='o',
                        cancel_pub=Pub(), ka_pub=Pub(), req_pub=Pub(), last_tick=0.0)
    n.active = {'command_id': 'r1', 'central_session': 'c1', 'ack': lambda s, d: acks.append((s, d)), 'accepted': False}
    n.pending_request = (time.monotonic() - 0.01, {'request_id': 'r1'})
    n.sample = lambda name: (None, None) if gate_age_s is None else (gate_age_s, {'central_session': session})
    n._finish = lambda status, detail: DistributedAgent._finish(n, status, detail)
    return n, acks


class ReconcileTest(unittest.TestCase):
    def run_tick(self, *a, **k):
        n, acks = agent(*a, **k)
        DistributedAgent.tick(n)
        return n, acks

    def test_fresh_gate_keeps_mission_and_sends_request(self):
        for age in (0.0, 0.1, CENTRAL_SILENCE_S - 0.1):
            n, acks = self.run_tick(age)
            self.assertEqual(acks, [], age)
            self.assertIsNotNone(n.active)
            self.assertEqual(len(n.req_pub.sent), 1)

    def test_silent_gate_requires_reconciliation(self):
        for age in (CENTRAL_SILENCE_S + 0.1, None):
            n, acks = self.run_tick(age)
            self.assertEqual([s for s, _ in acks], ['RECONCILIATION_REQUIRED'], age)
            self.assertIsNone(n.active)

    def test_central_session_change_requires_reconciliation(self):
        n, acks = self.run_tick(0.1, session='c2')
        self.assertEqual([s for s, _ in acks], ['RECONCILIATION_REQUIRED'])
        self.assertIsNone(n.active)


if __name__ == '__main__':
    unittest.main()
