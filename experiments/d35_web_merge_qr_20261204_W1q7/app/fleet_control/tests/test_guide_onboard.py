"""[2026-12-04] 온보드 NAV 구성의 방문자 안내 허가: 운영자 임무와 같은 검사를 쓰는지, 거부해야 할 때 거부하는지.

학습 메모: safety_context 와 dispatch_next 를 흉내 내지 않고 실제 코드를 그대로 돌린다. 로봇 보고만 합성 값이다(ROS·실차 없음).
모든 거부 시험은 setUp 의 '허용' 구성에서 한 가지만 망가뜨린다(전부 막혀 있어 통과하는 착시를 막는다).
"""
import shutil
import sys
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / 'server'))

import test_phase5_guide as base                                   # noqa: E402
from fleet_server.db import DB                                     # noqa: E402
from fleet_server.map_registry import MapRegistry                  # noqa: E402
from fleet_server.service import ApiError, Fleet                   # noqa: E402

OPER, ADMIN = base.OPER, base.ADMIN


def cfg(**kw):
    d = dict(offline_after_s=6, command_ttl_s=120, resend_after_s=1, require_operating_mode=False, require_supervisor_ready=False,
             onboard_navigation=True, onboard_allow_motion=True, onboard_nav_unverified=False, onboard_locked_mapping=False)
    d.update(kw)
    return SimpleNamespace(**d)


class Onboard(unittest.TestCase):
    CFG = {}

    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.reg = MapRegistry(f'{self.tmp}/map_registry.db', f'{self.tmp}/map_store')
        self.reg.create_facility('fac', 'Campus', actor='t'); self.reg.create_building('bld', 'fac', 'H', actor='t')
        self.reg.create_floor('fl1', 'bld', 'R107', actor='t'); self.reg.create_area('ar1', 'fl1', 'Lobby', actor='t')
        self.mv = self.register('verified', 80)
        self.reg.verify_map_version(self.mv['map_version_id'], status='VERIFIED', evidence={'method': 'unit'}, actor='t', actor_role='admin', reason='unit')
        self.unv = self.register('unverified', 81)
        self.db = DB(':memory:'); self.f = Fleet(self.db, cfg(**self.CFG)); self.f.map_registry = self.reg
        self.f.robots['R'] = {
            'robot_id': 'R', 'online': True, 'reconciled': True, 'state_ts': time.time(), 'last_seen': time.time(),
            'agent': {'boot_id': 'a1', 'protocol_version': 2, 'safety_contract_version': 1, 'mode': 'real', 'simulated': False,
                      'navigation_profile': 'onboard_nav', 'navigation_localization': True, 'onboard_allow_motion': True, 'missions_enabled': True},
            'state': {'execution': {'active': None, 'nav2_goals': {'known': True, 'active_count': 0}}, 'lidar': {'status': 'OK'},
                      'nav2': {'status': 'READY', 'action_server_ready': True},      # [d31] 실제 Agent 가 항상 보내는 항목
                      'onboard': {'safety_boot': 'sb1', 'safety_epoch': 3, 'motor': {'output': 'ARMED', 'problem': None},
                                  'safety': {'state': 'NORMAL', 'latched': False, 'age_s': 0.1, 'motor_output': 'ARMED'}}}}
        self.epoch = self.f.lease_action('R', OPER, 'acquire', 300)['epoch']
        self.load(self.mv, verified=True)
        self.f.upsert_destination(OPER, {'name': 'Info desk', 'map_version_id': self.mv['map_version_id'], 'x': 0.0, 'y': 0.0, 'area_id': 'ar1'})
        self.d = self.f.destinations(internal=True)[0]
        self.f.set_guide_service(OPER, {'robot_id': 'R', 'enabled': True})
        self.link = self.f.create_visitor_link(ADMIN, {'label': 'qr', 'ttl_s': 3600})

    def tearDown(self):
        self.reg.close(); shutil.rmtree(self.tmp, ignore_errors=True)

    def register(self, label, width):
        return self.reg.register_map_bundle(floor_id='fl1', label=label, yaml_bytes=base.YAML, pgm_bytes=base.pgm(w=width), actor='t', actor_role='operator')['map_version']

    def load(self, mv, verified, localized=True):
        sha = mv['sha256']['pgm_sha256'] if 'sha256' in mv else mv['pgm_sha256']
        self.f._nav_save('R', {'request_id': 7, 'map_version_id': mv['map_version_id'], 'pgm_sha256': sha, 'map_verified': verified,
                               'initial_pose': {'x': 0, 'y': 0, 'yaw': 0, 'seq': 1}})
        self.f.robots['R']['state']['localization'] = {'status': 'CONFIRMED' if localized else 'DEGRADED', 'request_id': 7,
                                                       'map_version_id': mv['map_version_id'], 'initial_pose_seq': 1}

    def onboard(self):
        return self.f.robots['R']['state']['onboard']

    def ask(self, session='s' * 24):
        self.f.robots['R']['state_ts'] = self.f.robots['R'].get('state_ts_override') or time.time()
        visitor = self.f.visitor_auth('Visitor ' + self.link['token'], session)
        return self.f.create_guide_request(visitor, {'destination_id': self.d['destination_id']})

    def missions(self):
        return self.db.q('SELECT * FROM missions')

    def refused(self, reason):
        r = self.ask()
        self.assertEqual((r['status'], r['reason']), ('UNAVAILABLE', reason))
        self.assertEqual(self.missions(), [])
        self.assertEqual(self.db.q('SELECT * FROM commands'), [])

    def operator_refused(self):
        """같은 상태에서 운영자 임무도 거절되는가(안내가 운영자보다 느슨해지지 않았는지의 대조)."""
        with self.assertRaises(ApiError) as e:
            self.f.create_mission('R', 'navigate_to_pose', {'frame_id': 'map', 'x': 0.0, 'y': 0.0, 'yaw_rad': 0.0}, created_by='operator', lease_epoch=self.epoch)
        return e.exception.code


class Allowed(Onboard):
    def test_armed_robot_gets_one_mission_through_the_normal_path(self):
        r = self.ask()
        self.assertEqual(r['status'], 'ACCEPTED', r)
        m = self.missions()
        self.assertEqual((len(m), m[0]['created_by']), (1, 'operator'))          # 방문자가 아니라 서비스를 연 운영자의 제어권
        cmd = self.db.q("SELECT * FROM commands WHERE type='navigate_to_pose'")
        self.assertEqual(len(cmd), 1)
        self.assertIn('"operation_mode": "NAVIGATION"', cmd[0]['payload_json'])
        self.assertIn('"localization_status": "CONFIRMED"', cmd[0]['payload_json'])

    def test_locked_motor_is_treated_like_an_operator_mission(self):
        self.onboard()['motor']['output'] = 'LOCKED'; self.onboard()['safety']['motor_output'] = 'LOCKED'
        self.assertEqual(self.ask()['status'], 'ACCEPTED')

    def test_missing_supervisor_is_not_reported_as_healthy(self):
        self.assertEqual(self.ask()['status'], 'ACCEPTED')
        rd = self.f.readiness('R')
        self.assertEqual(rd['level'], 'FAULT')
        self.assertIn('SUPERVISOR_NOT_REPORTING', rd['reasons'])


class Refused(Onboard):
    def test_offline(self):
        self.f.robots['R']['online'] = False
        self.refused('ROBOT_OFFLINE')

    def test_stale_state(self):
        self.f.robots['R']['state_ts_override'] = time.time() - 10
        self.refused('ROBOT_NOT_READY')

    def test_latched(self):
        self.onboard()['safety']['latched'] = True
        self.refused('ROBOT_NOT_READY'); self.assertEqual(self.operator_refused(), 'robot_not_ready')

    def test_safety_state_not_normal(self):
        self.onboard()['safety']['state'] = 'STOPPED'
        self.refused('ROBOT_NOT_READY'); self.assertEqual(self.operator_refused(), 'safety_not_ready')

    def test_safety_report_old(self):
        self.onboard()['safety']['age_s'] = 9.0
        self.refused('ROBOT_NOT_READY')

    def test_motor_path_problem(self):
        self.onboard()['motor']['problem'] = 'DRIVER_INHIBITED'
        self.refused('ROBOT_NOT_READY'); self.assertEqual(self.operator_refused(), 'robot_not_ready')

    def test_motor_report_missing(self):
        del self.onboard()['motor']
        self.refused('ROBOT_NOT_READY')

    def test_motor_output_mismatch(self):
        self.onboard()['safety']['motor_output'] = 'LOCKED'
        self.refused('ROBOT_NOT_READY')

    def test_agent_did_not_declare_drive_approval(self):
        self.f.robots['R']['agent']['onboard_allow_motion'] = False
        self.refused('ROBOT_NOT_READY'); self.assertEqual(self.operator_refused(), 'robot_not_ready')

    def test_lidar_lost(self):
        self.f.robots['R']['state']['lidar'] = {'status': 'STALE'}
        self.refused('ROBOT_NOT_READY')

    def test_reconciliation_required(self):
        self.f.robots['R']['reconciliation_required'] = True
        self.refused('ROBOT_NOT_READY')

    def test_localization_lost(self):
        self.load(self.mv, verified=True, localized=False)
        self.refused('ROBOT_NOT_LOCALIZED'); self.assertIn(self.operator_refused(), ('robot_not_ready', 'safety_not_ready', 'localization_not_confirmed'))

    def test_other_map(self):
        self.load(self.unv, verified=False)
        self.refused('ROBOT_ON_OTHER_MAP')

    def test_map_loaded_before_verification(self):
        self.load(self.mv, verified=False)
        self.refused('ROBOT_NOT_READY'); self.assertEqual(self.operator_refused(), 'safety_not_ready')

    def test_service_closed(self):
        self.f.set_guide_service(OPER, {'robot_id': 'R', 'enabled': False})
        self.refused('SERVICE_CLOSED')

    def test_operator_lease_released(self):
        self.f.lease_action('R', OPER, 'release', None)
        self.refused('OPERATOR_LEASE_CHANGED')

    def test_floor_not_published(self):
        self.f.visitor_floor_gate = lambda floor_id: False
        with self.assertRaises(ApiError) as e:
            self.ask()
        self.assertEqual(e.exception.code, 'unknown_destination')
        self.assertEqual(self.missions(), [])

    def test_nav2_busy_creates_no_mission(self):
        self.f.robots['R']['state']['execution'] = {'active': None, 'nav2_goals': {'known': True, 'active_count': 1}}
        r = self.ask()
        self.assertEqual(r['status'], 'QUEUED', r)
        self.assertEqual(self.missions(), [])


class UnverifiedOption(Onboard):
    CFG = {'onboard_nav_unverified': True}

    def test_unverified_map_is_never_guided_even_with_the_test_option(self):
        self.load(self.unv, verified=False)
        self.f.upsert_destination(OPER, {'name': 'Unverified desk', 'map_version_id': self.unv['map_version_id'], 'x': 0.0, 'y': 0.0})
        self.d = [d for d in self.f.destinations(internal=True) if d['name'] == 'Unverified desk'][0]
        self.refused('MAP_NOT_VERIFIED')


class ServerNotStartedForOnboard(unittest.TestCase):
    """서버 옵션이 꺼졌거나 Agent 가 온보드 NAV 를 선언하지 않으면 기존의 supervisor·운용 모드 조건이 그대로다."""

    def run_case(self, server=None, agent=None):
        case = Onboard('setUp')
        case.CFG = server or {}
        case.setUp()
        try:
            case.f.cfg = cfg(**(server or {}))
            case.f.robots['R']['agent'].update(agent or {})
            case.refused('ROBOT_NOT_READY')                  # 실차 Agent: supervisor 증거 없음
        finally:
            case.tearDown()

    def test_server_flag_off(self):
        self.run_case(server={'onboard_navigation': False})

    def test_agent_profile_missing(self):
        self.run_case(agent={'navigation_profile': None})

    def test_simulated_flag_mismatch(self):
        self.run_case(agent={'simulated': None})


class Queue(Onboard):
    def two(self):
        first, second = self.ask('a' * 24), self.ask('b' * 24)
        self.assertEqual((first['status'], second['status']), ('ACCEPTED', 'QUEUED'))
        return first['request_id'], second['request_id']

    def state(self, rid):
        return tuple(self.db.one('SELECT status, reason FROM guide_requests WHERE request_id=?', (rid,)).values())

    def tick(self):
        self.f.robots['R']['state_ts'] = time.time()
        self.f.guide_tick()

    def test_healthy_busy_robot_keeps_the_queue(self):
        _, second = self.two()
        self.tick()
        self.assertEqual(self.state(second)[0], 'QUEUED')

    def test_latch_drops_waiting_request_and_release_runs_nothing(self):
        first, second = self.two()
        self.onboard()['safety']['latched'] = True
        self.tick()
        self.assertEqual(self.state(second), ('FAILED', 'ROBOT_BLOCKED'))
        self.onboard()['safety']['latched'] = False
        self.db.x("UPDATE missions SET status='SUCCEEDED'")
        self.tick()
        self.assertEqual(len(self.missions()), 1)

    def test_localization_loss_drops_waiting_request(self):
        _, second = self.two()
        self.load(self.mv, verified=True, localized=False)
        self.tick()
        self.assertEqual(self.state(second), ('FAILED', 'ROBOT_BLOCKED'))


if __name__ == '__main__':
    unittest.main()
