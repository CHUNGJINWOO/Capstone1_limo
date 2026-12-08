"""D5 단위 시험(ROS 없음): 목표 게이트 판정·상태기계, 명령 결속 상태기계, 로컬 IPC 형식.
실행: python3 -s -B tests/test_d5_unit.py  — 검증 수준 'unit'. 실제 DDS·Nav2·Edge Gate는 이 시험에 없다."""
import os
import random
import sys
import tempfile
import time
import unittest
from pathlib import Path

import numpy as np

CAND = Path(__file__).resolve().parents[1] / 'candidate'
sys.path[:0] = [str(CAND / 'gate'), str(CAND / 'edge_link')]
import d5_wire as wire                                                    # noqa: E402
from d2_staging_guard import Config as GuardConfig, StagingGuard             # noqa: E402
from d5_command_binder import ACTIVE as B_ACTIVE, APPROVING, ARMING, HOLD, OPENING, STANDBY, CommandBinder, Config   # noqa: E402
from goal_gate_core import (ACTIVE, CANCELING, CANCEL_UNCONFIRMED, IDLE, PLANNING, GoalGate as _Gate, Grid, MapInfo,
                            Policy, Request, check_path, map_identity_digest)   # noqa: E402


def GoalGate(policy=None):
    """기존 시험은 SP1의 mock 프로파일(실차와 같은 증거 요구, 선언만 mock)로 돌린다. state()가 정상 증거를 모두 담는다."""
    return _Gate(policy or Policy(profile='mock'))


def safety(**over):
    return {**{'state': 'NORMAL', 'safety_state': 'NORMAL', 'cmd_blocked': False, 'fault_latched': False, 'boot_id': 'sg1',
               'fault_epoch': 1, 'fault_epoch_pending': 0, 'status_seq': 10, 'order_ok': True, 'order_problem': None,
               'require_operator_unlatch': True, 'enable_auto_reverse': False, 'publishers': 1, 'age_s': 0.1, 'not_ready': [],
               'cmd_input': {'state': 'BOUND', 'allowed': ['fleet_motion_watchdog']}}, **over}


def watchdog(**over):
    return {**{'state': 'MOTION_AUTHORIZED', 'reason': '', 'boot_id': 'wd1', 'trips': 0, 'ready_to_submit': True,
               'shutting_down': False, 'publishers': 1, 'order_ok': True, 'order_problem': None, 'age_s': 0.1}, **over}


def evidence():
    return {'clock': {'ok': True, 'reason': 'OK'}, 'safety': safety(), 'watchdog': watchdog(),
            'edge_gate_watch': {'topic': '/fleet/motion_watchdog/status', 'timeout_ms': 600, 'edge_boot_id': '7', 'age_s': 0.5},
            'declared': {'edge_profile': 'mock', 'edge_chrony': 'synthetic', 'central_chrony': 'synthetic', 'filter': 'latest',
                         'session_id': 'ck1', 'age_s': 0.3}, 'sim_clock': None}


def world():
    """4 m × 4 m 자유 공간(0.05 m 격자). x≥3.0 영역은 미지, (2.0,2.0) 주변은 점유 블록."""
    data = np.zeros((80, 80), dtype=np.int8)
    data[:, 60:] = -1
    data[38:43, 38:43] = 100
    grid = Grid(0.05, 0.0, 0.0, data)
    cost = np.zeros((80, 80), dtype=np.int8)
    cost[:, 60:] = -1
    cost[34:47, 34:47] = 99
    return grid, Grid(0.05, 0.0, 0.0, cost)


def state(**over):
    grid, cost = world()
    s = {'sim_time': False,
         'central': {'session': 'c1', 'edge_session': ['edge-7', 1], 'edge_boot': '7',
                     'blocks': ['OFFLINE_PROFILE_NO_MOTION'], 'sensor_fresh': True, 'age_s': 0.1},
         'edge': {'link': True, 'age_s': 0.05, 'binder': 'STANDBY', 'binder_reason': '', 'boot_id': '7', 'fault_epoch': 3,
                  'edge_state': 'DRIVING', 'writer_fault': {}, **evidence()},
         'map': MapInfo('slam-c1', 'live', grid, True, 'h'), 'costmap': cost,
         'localization': {'ok': True, 'reason': 'OK', 'age_s': 0.1, 'pose': [0.5, 0.5, 0.0]},
         'motion': {'odom_age_s': 0.05, 'stationary_s': 0.0}}
    for k, v in over.items():
        if isinstance(v, dict) and isinstance(s.get(k), dict):
            s[k] = {**s[k], **v}
        else:
            s[k] = v
    return s


def req(rid='r1', x=1.0, y=1.0, **over):
    d = dict(request_id=rid, source='operator', x=x, y=y, yaw=0.0, frame_id='map', map_id='slam-c1', map_version='live',
             central_session='c1', edge={'boot_id': '7', 'session_id': 'edge-7', 'epoch': 1})
    d.update(over)
    return Request(**d)


def path(a=(0.5, 0.5), b=(1.0, 1.0), n=20):
    return [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n + 1)]


def kinds(actions):
    return [a[0] for a in actions]


def result_of(actions):
    return next(((a[2], a[3]) for a in actions if a[0] == 'result'), None)


class GateTest(unittest.TestCase):
    def setUp(self):
        self.g = GoalGate()
        self.t = 100.0
        self.g.update(state(), self.t)

    def arm(self):
        self.g.arm_request('admin', 'c1', self.t)
        self.assertIsNotNone(self.g.arm, self.g.last_reject)

    def activate(self, r=None):
        self.arm()
        a = self.g.request(r or req(), self.t)
        self.assertEqual(kinds(a), ['result', 'plan'], a)
        a = self.g.on_path(a[-1][1], True, path(), self.t)
        self.assertEqual(self.g.state, ACTIVE, a)
        return a[-1][1]

    def test_requires_arm(self):
        a = self.g.request(req(), self.t)
        self.assertEqual(result_of(a), ('REJECTED', 'DRIVE_NOT_AUTHORIZED:NOT_ARMED'))
        self.assertFalse(self.g.authority()['authorize'])

    def test_arm_opens_edge_when_hold(self):
        self.g.update(state(edge={'binder': 'HOLD'}), self.t)
        a = self.g.arm_request('admin', 'c1', self.t)
        self.assertIn('edge_open', kinds(a))
        self.assertIsNone(self.g.arm)
        self.g.update(state(), self.t + 0.5)
        self.assertIsNotNone(self.g.arm)

    def test_arm_fails_with_reason_if_edge_latched(self):
        s = state(edge={'binder': 'HOLD', 'binder_reason': 'OPEN_REJECTED:LATCHED_RESET_REQUIRED'})
        self.g.update(s, self.t)
        self.g.arm_request('admin', 'c1', self.t)
        a = self.g.update(s, self.t + 4.0)
        self.assertIn('LATCHED_RESET_REQUIRED', str(a))
        self.assertIsNone(self.g.arm)

    def test_validation_codes(self):
        self.arm()
        grid, cost = world()
        cases = [
            (req('a', central_session='old'), None, 'SESSION_MISMATCH'),
            (req('b', edge={'boot_id': '6', 'session_id': 'edge-7', 'epoch': 1}), None, 'SESSION_MISMATCH'),
            (req('c', edge={'boot_id': '7', 'session_id': 'edge-7', 'epoch': 2}), None, 'SESSION_MISMATCH'),
            (req('d', map_id='other'), None, 'MAP_VERSION_MISMATCH'),
            (req('e', frame_id='odom'), None, 'FRAME_NOT_MAP'),
            (req('f', x=float('nan')), None, 'NON_FINITE'),
            (req('g', x=9.0), None, 'OUT_OF_MAP'),
            (req('h', x=2.0, y=2.0), None, 'OCCUPIED_OR_LETHAL'),
            (req('i', x=3.5, y=1.0), None, 'UNKNOWN_NOT_ALLOWED'),
            (req('j', x=2.28, y=2.0), None, 'OCCUPIED_OR_LETHAL'),        # costmap 내접 영역
            (req('k', x=2.9, y=1.0), None, 'UNKNOWN_NOT_ALLOWED'),        # footprint가 미지에 걸침
            (req('l', x=0.05, y=1.0), None, 'OUT_OF_MAP'),
        ]
        for r, _, want in cases:
            self.assertEqual(result_of(self.g.request(r, self.t)), ('REJECTED', want), r.request_id)
        self.assertEqual(self.g.state, IDLE)

    def test_central_and_localization_blocks(self):
        for over, want in (({'central': {'blocks': ['OFFLINE_PROFILE_NO_MOTION', 'EDGE_INPUT_STALE']}}, 'CENTRAL_BLOCKED:EDGE_INPUT_STALE'),
                           ({'central': {'sensor_fresh': False}}, 'SENSOR_NOT_FRESH'),
                           ({'central': {'age_s': 2.0}}, 'CENTRAL_STATE_STALE'),
                           ({'edge': {'link': False}}, 'EDGE_LINK_LOST'),
                           ({'edge': {'boot_id': '8'}}, 'EDGE_BOOT_MISMATCH'),
                           ({'edge': {'writer_fault': {'/central/cmd_vel': 2}}}, 'FOREIGN_WRITER:/central/cmd_vel'),
                           ({'localization': {'ok': False, 'reason': 'TF_STALE'}}, 'LOCALIZATION_INVALID:TF_STALE'),
                           ({'costmap': None}, 'COSTMAP_UNAVAILABLE'), ({'map': None}, 'MAP_UNAVAILABLE')):
            g = GoalGate()
            g.update(state(), 1.0)
            g.arm_request('admin', 'c1', 1.0)
            g.s = state(**over)
            self.assertEqual(result_of(g.request(req(), 1.0)), ('REJECTED', want))

    def test_path_checks(self):
        s = state()
        self.assertIsNone(check_path(path(), (1.0, 1.0), s, self.g.p))
        self.assertEqual(check_path([], (1.0, 1.0), s, self.g.p), 'UNREACHABLE')
        self.assertEqual(check_path(path(b=(1.6, 1.0)), (1.0, 1.0), s, self.g.p), 'PATH_ENDPOINT_MISMATCH')
        self.assertEqual(check_path([(0.5, 0.5), (3.5, 0.5), (2.5, 1.0)], (2.5, 1.0), s, self.g.p), 'PATH_THROUGH_UNKNOWN')
        through = [(0.5, 2.0), (2.7, 2.0)]
        self.assertEqual(check_path(through, (2.7, 2.0), s, self.g.p), 'PATH_THROUGH_LETHAL')      # costmap 내접 영역이 먼저 걸린다
        s['costmap'].data[:, :] = 0
        self.assertEqual(check_path(through, (2.7, 2.0), s, self.g.p), 'PATH_THROUGH_OCCUPIED')

    def test_authority_lifecycle_and_duplicate(self):
        token = self.activate()
        auth = self.g.authority()
        self.assertTrue(auth['authorize'])
        self.assertEqual((auth['boot_id'], auth['fault_epoch']), (7, 3))
        self.assertEqual(result_of(self.g.request(req('r2', 1.2, 1.2), self.t)), ('REJECTED', 'BUSY'))
        self.assertEqual(result_of(self.g.request(req(), self.t)), ('ACTIVE', ''))      # 같은 ID는 재실행 없음
        a = self.g.on_nav_result(token, 'SUCCEEDED', self.t)
        self.assertEqual(result_of(a), ('SUCCEEDED', ''))
        self.assertFalse(self.g.authority()['authorize'])
        a = self.g.request(req(), self.t)
        self.assertEqual((kinds(a), result_of(a)), (['result'], ('SUCCEEDED', '')))

    def invalidation(self, over, want):
        token = self.activate()
        a = self.g.update(state(**over), self.t + 0.1)
        self.assertIn('cancel_nav', kinds(a), a)
        self.assertEqual(self.g.state, CANCELING)
        self.assertFalse(self.g.authority()['authorize'])
        self.assertIn(want, self.g.last_invalidation or self.g.cancel_reason)
        # 상태가 정상으로 돌아와도 arm·목표가 되살아나지 않는다
        self.g.on_nav_result(token, 'CANCELED', self.t + 0.2)
        a = self.g.update(state(), self.t + 0.3)
        self.assertEqual(self.g.state, IDLE)
        self.assertIsNone(self.g.arm)
        self.assertNotIn('send_nav', kinds(a))
        self.assertFalse(self.g.authority()['authorize'])

    def test_inv_fault_epoch(self):
        self.invalidation({'edge': {'fault_epoch': 4}}, 'GENERATION_CHANGED')

    def test_inv_edge_restart(self):
        self.invalidation({'edge': {'boot_id': '8'}, 'central': {'edge_boot': '8'}}, 'GENERATION_CHANGED')

    def test_inv_central_restart(self):
        self.invalidation({'central': {'session': 'c2'}}, 'GENERATION_CHANGED')

    def test_inv_epoch(self):
        self.invalidation({'central': {'edge_session': ['edge-7', 2]}}, 'GENERATION_CHANGED')

    def test_inv_link(self):
        self.invalidation({'edge': {'link': False}}, 'EDGE_LINK_LOST')

    def test_inv_binder_hold(self):
        self.invalidation({'edge': {'binder': 'HOLD', 'binder_reason': 'EDGE_TIMEOUT_STOPPED:x'}}, 'EDGE_NOT_READY')

    def test_inv_sensor(self):
        self.invalidation({'central': {'sensor_fresh': False}}, 'SENSOR_NOT_FRESH')

    def test_inv_localization(self):
        self.invalidation({'localization': {'ok': False, 'reason': 'TF_STALE'}}, 'LOCALIZATION_INVALID')

    def test_safety_gate_block_and_stale(self):
        for bad, want in ((safety(state='FAILSAFE_ICP_DEGRADED', cmd_blocked=True), 'EDGE_SAFETY_BLOCKED:FAILSAFE_ICP_DEGRADED'),
                          (safety(age_s=3.0), 'EDGE_SAFETY_STATUS_STALE'),
                          (None, 'EDGE_SAFETY_STATUS_STALE')):
            self.setUp()
            self.invalidation({'edge': {'safety': bad}}, want)

    def test_latched_while_idle_blocks_arm(self):
        for st in ('STALL_LATCHED', 'FAILSAFE_ICP_DEGRADED', 'FAILSAFE_SENSOR_TIMEOUT', 'INITIALIZING', 'UNKNOWN_FUTURE_STATE'):
            g = GoalGate()
            s = state(edge={'safety': safety(state=st)})
            g.update(s, 1.0)
            a = g.arm_request('admin', 'c1', 1.0)
            self.assertIsNone(g.arm, st)
            self.assertIn('EDGE_SAFETY_BLOCKED:' + st, str(a) + str(g.update(s, 5.0)))
            self.assertEqual(result_of(g.request(req('q'), 5.0))[1], 'EDGE_SAFETY_BLOCKED:' + st)

    def test_stall_pending_refuses_new_approval_but_keeps_active_drive(self):
        pending = state(edge={'safety': safety(state='STALL_PENDING')})
        g = GoalGate()
        g.update(pending, 1.0)
        g.arm_request('admin', 'c1', 1.0)
        self.assertIsNone(g.arm)                                    # SP1: 새 승인은 NORMAL만(실차 계열 프로파일)
        self.activate()
        self.g.update(pending, self.t + 0.1)                        # 승인된 주행의 판정 중 상태는 Safety Gate에 맡긴다(기존 동작)
        self.assertIsNotNone(self.g.arm)
        self.assertEqual(self.g.state, ACTIVE)

    def test_clearance_margin(self):
        self.arm()
        self.assertEqual(result_of(self.g.request(req('m', 2.37, 2.0), self.t))[0], 'REJECTED')

    def test_goal_becomes_occupied_cancels_goal_only(self):
        token = self.activate()
        s = state()
        s['map'].grid.data[18:23, 18:23] = 100
        a = self.g.update(s, self.t + 0.1)
        self.assertIn('cancel_nav', kinds(a))
        self.assertIsNotNone(self.g.arm)
        self.g.on_nav_result(token, 'CANCELED', self.t)
        self.assertEqual(self.g.requests['r1'], {'outcome': 'CANCELED', 'code': 'GOAL_BECAME_OCCUPIED'})

    def test_saved_map_version_change(self):
        grid, _ = world()
        saved = MapInfo('office', 'v3', grid, False, 'h')
        g = GoalGate()
        g.update(state(map=saved), 1.0)
        # [V6] 저장 지도 arm에는 지금 격자의 지문이 든 허가가 필요하다.
        g.arm_request('admin', 'c1', 1.0, {'v': 1, 'map_version_id': 'office-v3', 'map_id': 'office', 'map_version': 'v3',
                                           'identity_sha256': map_identity_digest(grid)})
        self.assertEqual(result_of(g.request(req('s0', map_id='office', map_version='v2'), 1.0)), ('REJECTED', 'MAP_VERSION_MISMATCH'))
        a = g.request(req('s1', map_id='office', map_version='v3'), 1.0)
        g.on_path(a[-1][1], True, path(), 1.0)
        self.assertEqual(g.state, ACTIVE)
        a = g.update(state(map=MapInfo('office', 'CONTENT_CHANGED', grid, False, 'i')), 1.1)
        self.assertIn('cancel_nav', kinds(a))
        # [V6] 지도 내용이 바뀌면 목표 판정보다 먼저 arm의 지도 허가가 깨져 승인 전체가 해제된다(이전 사유 MAP_VERSION_CHANGED).
        self.assertIn('MAP_PERMIT_MISMATCH', g.cancel_reason)
        self.assertIsNone(g.arm)

    def test_plan_then_generation_change_rejected(self):
        self.arm()
        a = self.g.request(req(), self.t)
        self.g.s = state(edge={'fault_epoch': 9})
        b = self.g.on_path(a[-1][1], True, path(), self.t)
        self.assertEqual(result_of(b), ('REJECTED', 'GENERATION_CHANGED'))
        self.assertNotIn('send_nav', kinds(b))

    def test_ttl_expired(self):
        self.arm()
        a = self.g.request(req(ttl_s=1.0), self.t)
        self.assertEqual(result_of(self.g.on_path(a[-1][1], True, path(), self.t + 2)), ('REJECTED', 'EXPIRED'))

    def test_keepalive_and_lease(self):
        self.arm()
        r = req(owner_id='fleet', lease_epoch=5)
        self.assertEqual(result_of(self.g.request(r, self.t))[1], 'OWNER_KEEPALIVE_MISSING')
        self.g.keep_alive('fleet', 5, self.t)
        token = self.activate(req('r9', owner_id='fleet', lease_epoch=5))
        self.g.keep_alive('fleet', 6, self.t + 1)
        a = self.g.update(state(), self.t + 1)
        self.assertIn('cancel_nav', kinds(a))
        self.assertIn('LEASE_EPOCH_CHANGED', self.g.cancel_reason)

    def test_keepalive_lost(self):
        self.g.keep_alive('fleet', 5, self.t)
        self.activate(req('r9', owner_id='fleet', lease_epoch=5))
        self.assertIn('cancel_nav', kinds(self.g.update(state(), self.t + 4)))
        self.assertIn('OWNER_KEEPALIVE_LOST', self.g.cancel_reason)

    def test_cancel_unconfirmed_blocks(self):
        token = self.activate()
        a = self.g.cancel('r1', 'USER_CANCEL', self.t)
        self.assertEqual(kinds(a), ['result', 'cancel_nav'])
        self.assertEqual(result_of(a), ('CANCELING', 'USER_CANCEL'))
        self.assertFalse(self.g.authority()['authorize'])
        self.assertEqual(result_of(self.g.request(req('r2'), self.t)), ('REJECTED', 'BUSY'))
        self.g.update(state(), self.t + 6)
        self.assertEqual(self.g.state, CANCEL_UNCONFIRMED)
        self.assertEqual(result_of(self.g.request(req('r3'), self.t + 6)), ('REJECTED', 'CANCEL_UNCONFIRMED'))
        a = self.g.on_nav_result(token, 'CANCELED', self.t + 7)
        self.assertEqual(result_of(a), ('CANCELED', 'USER_CANCEL'))
        self.assertEqual(self.g.state, IDLE)

    def test_cancel_during_planning_never_sends(self):
        self.arm()
        a = self.g.request(req(), self.t)
        self.g.cancel('r1', 'USER_CANCEL', self.t)
        self.assertEqual(self.g.on_path(a[-1][1], True, path(), self.t), [])

    def test_foreign_goal(self):
        self.activate()
        a = self.g.on_foreign(['abcd'], self.t)
        self.assertIn('cancel_foreign', kinds(a))
        self.assertIn('cancel_nav', kinds(a))
        self.assertFalse(self.g.authority()['authorize'])
        self.assertEqual(result_of(self.g.request(req('z'), self.t)), ('REJECTED', 'FOREIGN_NAV_GOAL_ACTIVE'))

    def test_frontier_policy_and_mapping_states(self):
        f = Request('f1', 'frontier', 3.05, 1.0, 0.0)
        self.assertEqual(result_of(self.g.request(f, self.t))[1], 'MAPPING_NOT_RUNNING')
        self.assertIn('DRIVE_NOT_AUTHORIZED', str(self.g.mapping_op('start', self.t)))
        self.arm()
        self.assertIn('explore', kinds(self.g.mapping_op('start', self.t)))
        a = self.g.request(Request('f2', 'frontier', 3.05, 1.0, 0.0), self.t)
        self.assertEqual(kinds(a), ['result', 'plan'], a)
        tx, ty = a[-1][2], a[-1][3]
        self.assertLessEqual(tx, 3.0 - self.g.p.robot_radius + 0.03)           # 접근 지점은 미지 밖
        self.assertLess(((tx - 3.05) ** 2 + (ty - 1.0) ** 2) ** 0.5, 0.61)
        a = self.g.on_path(a[-1][1], True, path(b=(tx, ty)), self.t)
        token = a[-1][1]
        # 선점: 이전 목표의 종료가 확인되기 전에는 새 목표를 보내지 않는다
        a = self.g.request(Request('f3', 'frontier', 1.0, 3.5, 0.0), self.t)
        self.assertIn('cancel_nav', kinds(a))
        self.assertNotIn('plan', kinds(a))
        a = self.g.on_nav_result(token, 'CANCELED', self.t)
        self.assertIn('replay_frontier', kinds(a))
        # 미지 한가운데(접근 지점 없음)
        g2 = GoalGate()
        g2.update(state(), 1.0)
        g2.arm_request('admin', 'c1', 1.0)
        g2.mapping_op('start', 1.0)
        self.assertEqual(result_of(g2.request(Request('f9', 'frontier', 3.9, 1.0, 0.0), 1.0))[1], 'FRONTIER_NO_SAFE_APPROACH')

    def test_pause_needs_stationary_evidence_before_save(self):
        self.arm()
        self.g.mapping_op('start', self.t)
        self.g.mapping_op('pause', self.t)
        self.assertEqual(self.g.mapping, 'PAUSE_REQUESTED')
        self.assertIn('MAPPING_NOT_PAUSED', self.g.save_allowed())
        self.g.update(state(motion={'stationary_s': 0.2}), self.t + 0.2)
        self.assertEqual(self.g.mapping, 'PAUSE_REQUESTED')
        self.g.update(state(motion={'stationary_s': 1.2}), self.t + 1.2)
        self.assertEqual(self.g.mapping, 'PAUSED')
        self.assertIsNone(self.g.save_allowed())
        self.g.s = state(motion={'stationary_s': 0.0})
        self.assertEqual(self.g.save_allowed(), 'STATIONARY_NOT_CONFIRMED')


class FakeEdge:
    """binder 시험용 최소 Edge 모형(실제 계약 검증은 C++ Edge Gate를 쓰는 격리 ROS 시험이 담당)."""

    def __init__(self, b):
        self.b = b
        self.hb = dict(token=0, generation=0, session_id=0, state=0, boot_id=7, fault_epoch=3, approved=False, approval_epoch=0)
        self.sent = []

    def beat(self, now, **over):
        self.hb.update(over)
        self.hb['token'] += 1
        self.b.on_heartbeat(now, **self.hb)

    def run(self, now, auth=None, auto_approve=True):
        if auth is not None:
            self.b.on_authority(now, True, auth, 7, self.hb['fault_epoch'])
        out = self.b.tick(now)
        for kind, arg in out:
            if kind == 'open_session':
                self.hb.update(session_id=arg, generation=self.hb['generation'] + 1, state=1)
                self.b.on_open_result(now, True, self.hb['generation'], 99)
            elif kind == 'send':
                self.sent.append(arg)
                if arg['nonce'] == 99:
                    self.hb['state'] = 2
            elif kind == 'approve_drive' and auto_approve:
                self.hb.update(approved=True, approval_epoch=arg['approval_epoch'])
                self.b.on_approve_result(now, True, 'APPROVED', arg['authorization_id'])
            elif kind == 'revoke_drive':
                self.hb['approved'] = False
        return out


class BinderTest(unittest.TestCase):
    def setUp(self):
        self.b = CommandBinder(Config(issuer_id=9), random.Random(1))
        self.e = FakeEdge(self.b)
        self.t = 10.0

    def step(self, n=1, auth=None, vx=None, **hb):
        outs = []
        for _ in range(n):
            self.t += 0.02
            self.e.beat(self.t, **hb)
            if vx is not None:
                self.b.on_twist(self.t, vx, 0.1)
            outs += self.e.run(self.t, auth)
        return outs

    def to_standby(self):
        self.e.beat(self.t)
        self.assertEqual(self.b.operator_open(self.t), 'OK')
        self.step(20)
        self.assertEqual(self.b.state, STANDBY)

    def test_no_heartbeat_no_open(self):
        self.assertEqual(self.b.operator_open(self.t), 'NO_EDGE_HEARTBEAT')
        self.assertEqual(self.b.state, HOLD)

    def test_standby_only_zero_even_with_twist(self):
        self.to_standby()
        self.step(50, vx=0.1)
        self.assertEqual(self.b.state, STANDBY)
        self.assertTrue(self.e.sent)
        self.assertFalse([c for c in self.e.sent if c['vx'] or c['wz']])

    def test_authority_to_active_and_end(self):
        self.to_standby()
        self.step(10, auth='a1', vx=0.1)
        self.assertEqual(self.b.state, B_ACTIVE)
        self.assertTrue([c for c in self.e.sent if c['vx'] > 0])
        self.e.sent.clear()
        outs = self.step(25, vx=0.1)                    # authorization 갱신 중단 → 0.3 s 후 철회
        self.assertEqual(self.b.state, STANDBY)
        self.assertIn('revoke_drive', [k for k, _ in outs])
        self.assertEqual(self.e.sent[-1]['vx'], 0.0)
        self.e.sent.clear()
        self.step(20, auth='a1', vx=0.1)                # 끝난 authorization 재사용 금지
        self.assertEqual(self.b.state, STANDBY)
        self.assertFalse([c for c in self.e.sent if c['vx']])
        self.step(10, auth='a2', vx=0.1)
        self.assertEqual(self.b.state, B_ACTIVE)

    def test_explicit_false_authority_revokes_immediately(self):
        self.to_standby()
        self.step(10, auth='a1', vx=0.1)
        self.b.on_authority(self.t, False)
        outs = self.step(1, vx=0.1)
        self.assertIn('revoke_drive', [k for k, _ in outs])
        self.assertEqual(self.b.state, STANDBY)

    def test_binding_mismatch(self):
        self.to_standby()
        self.b.on_authority(self.t, True, 'x', 8, 3)
        self.assertNotIn('approve_drive', [k for k, _ in self.b.tick(self.t + 0.01)])
        self.b.on_authority(self.t, True, 'y', 7, 2)
        self.assertNotIn('approve_drive', [k for k, _ in self.b.tick(self.t + 0.02)])

    def test_stale_twist_zero_and_reverse_zero(self):
        self.to_standby()
        self.step(5, auth='a1', vx=0.1)
        self.e.sent.clear()
        self.step(30, auth='a1')                        # Nav2 속도 중단
        self.assertEqual(self.e.sent[-1]['vx'], 0.0)
        self.step(5, auth='a1', vx=-0.1)
        self.assertEqual(self.e.sent[-1]['vx'], 0.0)
        self.step(5, auth='a1', vx=float('nan'))
        self.assertEqual((self.e.sent[-1]['vx'], self.e.sent[-1]['wz']), (0.0, 0.0))
        self.step(5, auth='a1', vx=9.0)
        self.assertEqual(self.e.sent[-1]['vx'], 0.14)

    def test_edge_faults_hold_without_auto_reopen(self):
        for hb in ({'state': 4}, {'state': 5}, {'fault_epoch': 4}, {'boot_id': 8}, {'session_id': 1}):
            self.setUp()
            self.to_standby()
            self.step(10, auth='a1', vx=0.1)
            outs = self.step(1, auth='a1', vx=0.1, **hb)
            self.assertEqual(self.b.state, HOLD, hb)
            self.assertIn('revoke_drive', [k for k, _ in outs])
            self.e.sent.clear()
            self.step(30, auth='a2', vx=0.1, state=2, fault_epoch=3, boot_id=7)
            self.assertEqual(self.b.state, HOLD)
            self.assertEqual(self.e.sent, [])

    def test_heartbeat_loss(self):
        self.to_standby()
        self.step(10, auth='a1', vx=0.1)
        out = self.b.tick(self.t + 0.6)
        self.assertEqual(self.b.state, HOLD)
        self.assertNotIn('send', [k for k, _ in out])

    def test_late_approval_revoked(self):
        self.to_standby()
        self.t += 0.02
        self.e.beat(self.t)
        out = self.e.run(self.t, 'a1', auto_approve=False)
        arg = next(a for k, a in out if k == 'approve_drive')
        self.assertEqual(self.b.state, APPROVING)
        self.b.on_authority(self.t, False)
        self.step(1)
        self.b.on_approve_result(self.t, True, 'APPROVED', arg['authorization_id'])
        self.assertIn('revoke_drive', [k for k, _ in self.b.tick(self.t + 0.01)])
        self.assertEqual(self.b.state, STANDBY)


class SupervisionWireTest(unittest.TestCase):
    def test_new_channels_have_one_direction(self):
        for ch, ok, bad in ((wire.SUPERVISION, wire.DOWNSTREAM, wire.UPSTREAM), (wire.CANCEL_REQ, wire.UPSTREAM, wire.DOWNSTREAM)):
            frame = wire.pack(ch, b'{"x":1}')
            self.assertEqual(list(wire.Parser(ok).feed(frame))[0][0], ch)
            with self.assertRaises(wire.WireError):
                list(wire.Parser(bad).feed(frame))


class ClockGuardTest(unittest.TestCase):
    def connected(self, offset, unc, assume=False):
        g = StagingGuard(GuardConfig(assume_synced=assume))
        g.clock_offset_ns, g.clock_uncertainty_ns = offset, unc
        g.on_heartbeat(1.0, 10**18, 7, 2)
        return g.connected, g.clock_problem()

    def test_clock_basis_must_be_within_fence_limit(self):
        ms = 1_000_000
        self.assertEqual(self.connected(None, None), (False, 'CLOCK_OFFSET_UNKNOWN'))
        self.assertEqual(self.connected(0, None), (False, 'CLOCK_OFFSET_UNKNOWN'))
        self.assertEqual(self.connected(5 * ms, 5 * ms), (True, None))
        self.assertEqual(self.connected(-15 * ms, 5 * ms), (True, None))
        self.assertEqual(self.connected(15 * ms, 6 * ms), (False, 'CLOCK_OFFSET_EXCEEDS_LIMIT'))
        self.assertEqual(self.connected(50 * ms, 1 * ms), (False, 'CLOCK_OFFSET_EXCEEDS_LIMIT'))   # 오프셋을 알려 줘도 열지 않는다
        self.assertEqual(self.connected(-50 * ms, 1 * ms), (False, 'CLOCK_OFFSET_EXCEEDS_LIMIT'))
        self.assertEqual(self.connected(0, -1), (False, 'CLOCK_OFFSET_EXCEEDS_LIMIT'))
        self.assertEqual(self.connected(None, None, assume=True), (True, None))


class WireTest(unittest.TestCase):
    def test_parser_limits(self):
        p = wire.Parser(wire.UPSTREAM)
        frame = wire.pack(wire.SCAN, b'abc', 5)
        self.assertEqual(list(p.feed(frame[:7])), [])
        self.assertEqual(list(p.feed(frame[7:])), [(wire.SCAN, b'abc', 5)])
        with self.assertRaises(wire.WireError):
            list(wire.Parser(wire.UPSTREAM).feed(wire.pack(wire.TWIST, b'{}')))       # 방향 위반
        with self.assertRaises(wire.WireError):
            wire.pack(wire.SCAN, b'x' * 70000)
        bad = wire.HEADER.pack(wire.MAGIC, 1, wire.SCAN, 0, 10**7, 0)
        with self.assertRaises(wire.WireError):
            list(wire.Parser(wire.UPSTREAM).feed(bad))

    def test_link_roundtrip_overflow_disconnect(self):
        d = tempfile.mkdtemp()
        os.chmod(d, 0o700)
        got, states = [], []
        srv = wire.Link(d + '/s', True, lambda c, p, t: got.append((c, p)), lambda ok, w: states.append(('s', ok, w)))
        cli = wire.Link(d + '/s', False, lambda c, p, t: got.append((c, p)), lambda ok, w: states.append(('c', ok, w)))
        cli.send(wire.SCAN, b'before-connect')
        self.assertEqual(cli.dropped['scan_not_connected'], 1)
        srv.start()
        cli.start()
        deadline = time.time() + 5
        while not (srv.connected and cli.connected) and time.time() < deadline:
            time.sleep(0.02)
        cli.send(wire.SCAN, b'up')
        srv.send(wire.TWIST, b'{"vx":0}')
        time.sleep(0.3)
        self.assertIn((wire.SCAN, b'up'), got)
        self.assertIn((wire.TWIST, b'{"vx":0}'), got)
        cli.close()
        time.sleep(0.5)
        self.assertFalse(srv.connected)
        self.assertIn(('s', False, 'PEER_CLOSED'), states)
        srv.close()
        self.assertFalse(os.path.exists(d + '/s'))

    def test_open_directory_rejected(self):
        d = tempfile.mkdtemp()
        os.chmod(d, 0o755)
        with self.assertRaises(wire.WireError):
            wire.Link(d + '/s', True, None, None).start()


if __name__ == '__main__':
    unittest.main(verbosity=1)
