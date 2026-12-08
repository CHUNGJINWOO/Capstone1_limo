"""게이트·Agent 변경 제안(patches/) 단위 시험. ROS·DDS 없음: rclpy와 메시지 모듈은 껍데기로 대신한다.

D5_TREE 환경변수가 가리키는 트리(gate/, fleet_control/agent/...)를 시험한다. 기준에 돌리면 제안 항목은 FAIL이어야 한다.
검증 수준은 'unit'이며 실제 게이트 노드·Nav2·Edge Gate는 실행하지 않는다.
"""
import json
import os
import sys
import tempfile
import threading
import time
import types
import unittest
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np

TREE = Path(os.environ['D5_TREE']).resolve()
# SP1 안전 증거 고정값은 통합 후보의 단위 시험(tests/test_d5_unit.py)과 같은 것을 쓴다. 증거 계약이 바뀌면 여기도 함께 바뀐다.
sys.path[:0] = [str(TREE / 'gate'), str(TREE / 'fleet_control/agent/limo_robot_agent'), str(TREE.parent / 'tests')]


def _stub(name, **attrs):
    m = types.ModuleType(name)
    m.__dict__.update(attrs)
    sys.modules[name] = m


_any = type('Any', (), {'__init__': lambda self, *a, **k: None})
_stub('rclpy'); _stub('rclpy.executors', ExternalShutdownException=Exception); _stub('rclpy.node', Node=object)
_stub('rclpy.qos', DurabilityPolicy=NS(TRANSIENT_LOCAL=1), ReliabilityPolicy=NS(RELIABLE=1), QoSProfile=_any)
_stub('nav_msgs'); _stub('nav_msgs.msg', OccupancyGrid=_any)
_stub('std_msgs'); _stub('std_msgs.msg', String=_any)

import test_d5_unit as u                                                            # noqa: E402

from goal_gate_core import ACTIVE, IDLE, GoalGate as _Gate, Grid, MapInfo, Policy, Request   # noqa: E402
from limo_robot_agent import distributed_adapter as da                               # noqa: E402
from limo_robot_agent.core import AgentCore                                          # noqa: E402


def GoalGate(policy=None):
    """웹 계약 시험은 mock 프로파일(벽시계, 실차와 같은 증거 전부, Edge 선언만 mock)로 돌린다.

    왜: 게이트의 기본값은 가장 엄격한 real_drive라서 모의 증거로는 승인이 열리지 않아야 정상이다. 그 거부 동작은
    test_d5_v3_profile.py가 기본 게이트로 따로 확인한다. 여기서 판정 조건을 낮추는 것은 아니다."""
    return _Gate(policy or Policy(profile='mock'))


def world():
    data = np.zeros((80, 80), dtype=np.int8)
    return Grid(0.05, 0.0, 0.0, data), Grid(0.05, 0.0, 0.0, data.copy())


def gate_state():
    """모든 필수 안전 증거가 정상인 mock 입력. use_sim_time=False와 not_ready=[](Safety Gate가 준비 완료라고 보고)를 명시한다."""
    grid, cost = world()
    evidence = u.evidence()
    evidence['safety'] = u.safety(not_ready=[])
    return {'sim_time': False, 'central': {'session': 'c1', 'edge_session': ['edge-7', 1], 'edge_boot': '7', 'blocks': [], 'sensor_fresh': True, 'age_s': 0.1},
            'edge': {'link': True, 'age_s': 0.05, 'binder': 'STANDBY', 'binder_reason': '', 'boot_id': '7', 'fault_epoch': 3,
                     'edge_state': 'DRIVING', 'writer_fault': {}, **evidence},
            'map': MapInfo('slam-c1', 'live', grid, True, 'h'), 'costmap': cost,
            'localization': {'ok': True, 'reason': 'OK', 'age_s': 0.1, 'pose': [0.5, 0.5, 0.0]},
            'motion': {'odom_age_s': 0.05, 'stationary_s': 0.0}}


def request(rid, source='operator'):
    return Request(request_id=rid, source=source, x=1.0, y=1.0, yaw=0.0, frame_id='map', map_id='slam-c1', map_version='live',
                   central_session='c1', edge={'boot_id': '7', 'session_id': 'edge-7', 'epoch': 1})


def outcome(actions, rid):
    return next(((a[2], a[3]) for a in actions if a[0] == 'result' and a[1] == rid), None)


class GateProposal(unittest.TestCase):
    def setUp(self):
        self.g = GoalGate(); self.t = 100.0
        self.g.update(gate_state(), self.t)
        self.g.arm_request('admin', 'c1', self.t)
        self.assertIsNotNone(self.g.arm, self.g.last_reject)

    def test_operator_goal_refused_while_mapping_session_open(self):
        for mapping in ('RUNNING', 'PAUSE_REQUESTED', 'PAUSED', 'STOP_REQUESTED'):
            with self.subTest(mapping=mapping):
                self.g.mapping = mapping
                for source in ('operator', 'guidance'):
                    a = self.g.request(request(f'{mapping}-{source}', source), self.t)
                    self.assertEqual(outcome(a, f'{mapping}-{source}'), ('REJECTED', 'MAPPING_ACTIVE:' + mapping), a)
        self.assertEqual(self.g.state, IDLE)

    def test_operator_goal_accepted_after_stop(self):
        self.g.mapping = 'STOPPED'
        a = self.g.request(request('ok'), self.t)
        self.assertEqual(outcome(a, 'ok'), ('VALIDATING', ''), a)

    def test_mapping_start_refused_while_navigation_goal_active(self):
        a = self.g.request(request('nav'), self.t)
        path = [(0.5 + i * 0.025, 0.5 + i * 0.025) for i in range(21)]
        self.g.on_path(a[-1][1], True, path, self.t)
        self.assertEqual(self.g.state, ACTIVE)
        a = self.g.mapping_op('start', self.t)
        self.assertEqual(self.g.mapping, 'IDLE', a)
        self.assertIn('NAVIGATION_GOAL_ACTIVE', str(a))

    def test_stop_direction_still_accepted(self):
        self.g.mapping = 'RUNNING'
        self.g.mapping_op('stop', self.t)
        self.assertIn(self.g.mapping, ('STOP_REQUESTED', 'STOPPED'))

    def test_status_carries_recent_results(self):
        self.g.mapping = 'RUNNING'
        self.g.request(request('r-hist'), self.t)
        items = self.g.snapshot().get('recent_results')
        self.assertTrue(items and items[-1]['request_id'] == 'r-hist', items)


class AgentProposal(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory(); self.addCleanup(self.dir.cleanup)
        self.node = object.__new__(da.DistributedAgent)
        self.node.__dict__.update(lock=threading.RLock(), samples={}, events=[], active=None, cancel_acks=[], ops=[],
                                  pending_request=None, map=None, map_hash=None, map_version=0, robot_id='R', ka_count=0)
        self.core = AgentCore('R', 'http://127.0.0.1:9', 'unit', lambda: {}, self.node, {}, self.dir.name, log=lambda m: None)
        self.node.core = self.core

    def put(self, cid, status):
        self.core.seen[cid] = {'status': status, 'mission_id': 'm1', 'type': 'navigate_to_pose', 'detail': ''}

    def grid(self, yaw_z=0.0, yaw_w=1.0):
        self.node.map = NS(info=NS(width=4, height=4, resolution=0.05, origin=NS(position=NS(x=0.0, y=0.0),
                                   orientation=NS(x=0.0, y=0.0, z=yaw_z, w=yaw_w))),
                           header=NS(frame_id='map'), data=[0] * 16)

    def gate_sample(self, **status):
        self.node.samples['gate'] = (time.monotonic(), status)

    def test_map_meta_carries_identity_and_yaw_and_reuploads_on_identity_change(self):
        self.grid(yaw_z=0.7071067811865476, yaw_w=0.7071067811865476)
        self.gate_sample(map={'map_id': 'a', 'map_version': 'v1'})
        version, meta, _ = self.node.map_fn(None)
        self.assertEqual((meta.get('map_id'), meta.get('map_version')), ('a', 'v1'))
        self.assertAlmostEqual(meta['origin_yaw'], 1.5707963, places=5)
        self.assertIsNone(self.node.map_fn(version))
        self.gate_sample(map={'map_id': 'a', 'map_version': 'v2'})
        again = self.node.map_fn(version)
        self.assertTrue(again and again[1]['map_version'] == 'v2', again)

    def test_gate_result_is_journaled_as_terminal_evidence(self):
        self.put('c1', 'EXECUTING')
        self.node.active = {'command_id': 'c1', 'mission_id': 'm1', 'ack': lambda s, d='', p=None: self.core.ack('c1', s, d), 'accepted': True}
        self.node.on_result(NS(data=json.dumps({'request_id': 'c1', 'outcome': 'INVALIDATED', 'code': 'X'})))
        self.assertEqual(self.core.seen['c1'].get('terminal_source'), 'central_gate_result')

    def test_cancel_before_request_leaves_no_gate_evidence(self):
        self.put('c9', 'EXECUTING')
        ack = lambda s, d='', p=None: self.core.ack('c9', s, d)
        self.node.active = {'command_id': 'c9', 'mission_id': 'm1', 'ack': ack, 'accepted': False}
        self.node.pending_request = (time.monotonic() + 9, {'request_id': 'c9'})
        self.node.cancel_mission({'payload': {'mission_id': 'm1'}}, lambda *a: None)
        self.assertEqual(self.core.seen['c9']['status'], 'CANCELED')
        self.assertNotIn('terminal_source', self.core.seen['c9'])          # 게이트가 낸 결과가 아니다

    def test_missed_result_collects_evidence_but_does_not_unblock(self):
        self.put('c2', 'RECONCILIATION_REQUIRED')
        self.assertTrue(hasattr(self.node, 'collect_gate_evidence'), 'no evidence collector')
        self.node.collect_gate_evidence({'recent_results': [{'request_id': 'c2', 'outcome': 'INVALIDATED', 'code': ''}]})
        rec = self.core.seen['c2']
        self.assertEqual((rec['status'], rec.get('terminal_status')), ('RECONCILIATION_REQUIRED', 'CANCELED'))

    def test_cancel_unconfirmed_and_unknown_ids_give_no_evidence(self):
        self.put('c3', 'RECONCILIATION_REQUIRED')
        self.assertTrue(hasattr(self.node, 'collect_gate_evidence'), 'no evidence collector')
        self.node.collect_gate_evidence({'recent_results': [{'request_id': 'c3', 'outcome': 'CANCEL_UNCONFIRMED'},
                                                            {'request_id': 'zz', 'outcome': 'SUCCEEDED'}]})
        self.assertNotIn('terminal_source', self.core.seen['c3'])
        self.assertNotIn('zz', self.core.seen)

    def test_only_operator_recovery_plus_evidence_unblocks(self):
        self.put('c4', 'RECONCILIATION_REQUIRED')
        self.core._apply_recovery(['c4'])
        self.assertEqual(self.core.seen['c4']['status'], 'RECONCILIATION_REQUIRED')          # 서버 목록만으로는 안 풀린다
        self.core.seen['c4'].update(terminal_source='central_gate_result', terminal_status='CANCELED')
        self.core._apply_recovery(['other'])
        self.assertEqual(self.core.seen['c4']['status'], 'RECONCILIATION_REQUIRED')          # 증거만으로도 안 풀린다
        self.core._apply_recovery(['c4'])
        self.assertEqual(self.core.seen['c4']['status'], 'CANCELED')


if __name__ == '__main__':
    unittest.main()
