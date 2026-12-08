"""[D8 S1] 지도 승인 경계(서버·단일 구성 safety·guide). 소켓·ROS 없음, Central 보고는 모의, VERIFIED 대조는 임시 DB의 합성 자료.

이 시험의 PASS는 Fleet 서버가 명령을 내보내는 데까지의 근거다. Agent·Central 게이트·Edge·실제 움직임, 게이트 직접 요청은 다루지 않는다.
"""
import base64
import time
import unittest

import test_d5_v2_map as saved
import test_d5_web_contract as web
import test_phase5_guide as baseline
import test_safety_context_v1 as single
from fleet_server.service import Fleet


class Boundary(saved.Saved):
    """선택한 지도는 Guide fixture의 VERIFIED 버전이다. 상태 변화는 Registry 함수나 임시 DB 값으로 만든다."""

    def setUp(self):
        super().setUp()
        self.keys = 0

    def ready(self):
        self.assertEqual(self.select()[0], 202)
        self.apply()
        self.assertEqual(self.view()['state'], 'READY')

    def set_status(self, status):
        self.fixture.reg.x('UPDATE map_versions SET verification_status=? WHERE map_version_id=?', (status, self.mvid))

    def attempt(self):
        self.keys += 1
        return self.go('s1-%d' % self.keys)

    def refused(self, state):
        self.assertEqual(self.view()['state'], state)
        self.assertEqual(self.code(self.attempt()), 'saved_map_not_ready')
        self.assertEqual(self.code(self.op('arm')), 'saved_map_not_ready')
        self.assertFalse(self.f.robot_view(self.f.robots['R'])['distributed']['motion_allowed'])

    def stop_requests_pass(self):
        for op in ('mapping_pause', 'mapping_stop', 'disarm'):
            status, body = self.op(op)
            self.assertEqual(status, 202, (op, body))

    def commands(self, kind):
        return self.rows('commands', "type='%s'" % kind)

    def disarm_commands(self):
        return [c for c in self.commands('distributed_op') if '"disarm"' in c['payload_json']]

    def running_mission(self):
        status, view = self.attempt()
        self.assertEqual(status, 201, view)
        command = [c for c in self.report()['commands'] if c['type'] == 'navigate_to_pose'][0]
        self.ack(command['command_id'], 'ACCEPTED'); self.ack(command['command_id'], 'EXECUTING')
        return view['mission_id']


class CurrentStatusOnly(Boundary):
    def test_control_verified_applied_map_is_driven(self):
        self.ready()
        self.assertEqual(self.op('arm')[0], 202)
        self.running_mission()
        self.assertEqual(self.commands('cancel_mission'), [])

    def test_every_status_other_than_verified_is_refused(self):
        self.ready()
        for status in ('UNVERIFIED', 'SOMETHING_NEW', ''):
            self.set_status(status); self.refused('MAP_UNVERIFIED')
        for status in ('REVOKED', 'REJECTED'):
            self.set_status(status); self.refused('REGISTRY_MAP_REVOKED')
        self.assertEqual(self.f.central_map_selection('R')['verification_status'], 'VERIFIED')   # 선택 시점의 값은 판정에 쓰지 않는다
        self.stop_requests_pass()

    def test_registry_lookup_failure_is_refused(self):
        self.ready()
        original = self.f._map_row

        def broken(mvid):
            raise RuntimeError('registry down')
        self.f._map_row = broken
        try:
            self.refused('REGISTRY_UNAVAILABLE'); self.stop_requests_pass()
        finally:
            self.f._map_row = original

    def test_revoked_between_admission_and_delivery_is_not_sent(self):
        self.ready()
        status, view = self.attempt()
        self.assertEqual(status, 201, view)
        self.set_status('UNVERIFIED')
        delivered = self.report()['commands']
        self.assertEqual([c for c in delivered if c['type'] == 'navigate_to_pose'], [])
        self.assertNotIn(self.status_of(view['mission_id']), ('DISPATCHED', 'ACCEPTED', 'EXECUTING', 'SUCCEEDED'))

    def lose(self, how):
        self.ready()
        mission = self.running_mission()
        if how == 'UNVERIFIED':
            self.set_status('UNVERIFIED')
        else:
            self.fixture.reg.quarantine_map_version(self.mvid, reason='unit', actor='t', actor_role='admin')
        delivered = self.report()['commands']
        self.assertEqual([c['type'] for c in delivered if c['type'] == 'cancel_mission'], ['cancel_mission'])
        self.assertEqual(len(self.disarm_commands()), 1)
        self.report()
        self.assertEqual(len(self.disarm_commands()), 1)             # 앞 disarm 결과 전에는 다시 만들지 않는다
        return mission

    def test_verification_lost_while_driving_cancels_disarms_and_never_resumes(self):
        mission = self.lose('UNVERIFIED')
        self.set_status('VERIFIED'); self.report(); self.report()
        self.assertEqual(self.view()['state'], 'READY')
        opened = [c for c in self.commands('distributed_op') if '"arm"' in c['payload_json']]
        self.assertEqual((opened, len(self.commands('navigate_to_pose'))), ([], 1))      # 자동 arm·재전송 없음
        self.assertNotEqual(self.status_of(mission), 'SUCCEEDED')

    def test_quarantine_while_driving_cancels_and_disarms(self):
        self.lose('QUARANTINE')
        self.stop_requests_pass()

    def test_no_disarm_request_when_not_armed_or_map_fine(self):
        self.ready(); self.report()
        self.assertEqual(self.disarm_commands(), [])
        self.gate['armed'], self.gate['arm_id'] = False, None
        self.set_status('UNVERIFIED'); self.report()
        self.assertEqual(self.disarm_commands(), [])


class ReportedMode(Boundary):
    def test_selection_cleared_while_saved_map_is_applied(self):
        self.ready()
        self.f.db.x('DELETE FROM meta WHERE k=?', (self.f._central_map_key('R'),))
        self.report()
        self.refused('SELECTION_REQUIRED'); self.stop_requests_pass()
        self.assertGreaterEqual(len(self.disarm_commands()), 1)

    def test_saved_map_reported_as_live_is_refused(self):
        self.ready()
        self.central.update(slam='LIVE'); self.report()
        self.refused('APPLIED_MODE_UNCONFIRMED')
        self.f.db.x('DELETE FROM meta WHERE k=?', (self.f._central_map_key('R'),)); self.report()
        self.refused('LIVE_MAP_UNCONFIRMED')                                  # 실시간이라면서 등록 지도 ID

    def test_live_requires_a_current_positive_report(self):
        self.assertEqual(self.view()['state'], 'NONE')                        # 대조: 실시간 SLAM 보고
        self.assertEqual(self.mission('live-ok')[0], 201)
        for mode in (None, '', 'live', 'UNKNOWN'):
            self.central.update(slam=mode); self.report()
            self.assertEqual(self.view()['state'], 'LIVE_MAP_UNCONFIRMED', mode)
        del self.central['slam']; self.report()
        self.assertEqual(self.view()['state'], 'LIVE_MAP_UNCONFIRMED')
        self.assertNotEqual(self.op('mapping_start')[0], 202)

    def test_stale_central_report_does_not_open_driving(self):
        self.central.update(report_age_s=60); self.report()
        self.assertEqual(self.view()['state'], 'LIVE_MAP_UNCONFIRMED')
        self.assertNotEqual(self.mission('stale')[0], 201)
        self.assertNotEqual(self.code(self.op('mapping_stop')), 'saved_map_not_ready')     # 정지 요청은 지도 사유로 막지 않는다

    def test_old_selection_after_central_restart_in_live_mode(self):
        self.ready()
        # [D17] Central 재시작 → 앞 Lease 해제 → 운영자 재획득(그 뒤에도 지도 사유로 거부되는지 본다)
        self.central_restarted(lambda: self.central.update(slam='LIVE', map_id='slam-new', map_version='live', central_session='cs-new'))
        self.uploads += 1                                                      # 새 실시간 지도 그림(그림 불일치가 아닌 지도 사유로 거부되는지 본다)
        self.f.ingest_map('R', self.uploads, {'width': self.w, 'height': self.h, 'resolution': 0.05, 'origin_x': -2.0, 'origin_y': -2.0,
                                              'origin_yaw': 0.0, 'frame_id': 'map', 'map_id': 'slam-new', 'map_version': 'live'},
                          base64.b64encode(saved.png(self.w, self.h, self.cells)).decode())
        self.report()
        self.refused('SELECTED_NOT_APPLIED')


class Review(Boundary):
    """Claude-03 검토 항목: 런타임 Registry 상실, 겹친 무효화, 조회 예외, 정지 미확인, 전달 직전 폐기, 실시간 지도 일관성."""

    def lose_registry(self):
        """HTTP 시험 호출은 요청마다 fixture의 Registry를 다시 연결하므로, fixture의 참조를 비워 '실행 중 상실'을 만든다."""
        keep = self.fixture.reg
        self.fixture.reg = None
        self.f.map_registry = None
        self.addCleanup(setattr, self.fixture, 'reg', keep)

    def test_registry_lost_at_runtime_refuses_saved_driving_and_live_missions(self):
        self.ready()
        self.lose_registry(); self.report()
        self.assertTrue(self.f.map_registry_lost())
        self.refused('REGISTRY_MAP_INTEGRITY_FAILED'); self.stop_requests_pass()
        self.f.db.x('DELETE FROM meta WHERE k=?', (self.f._central_map_key('R'),))
        # 실시간 SLAM으로 바꾸고, 앞선 disarm 요청은 게이트의 해제 보고로 확인한 뒤 새로 arm한다. 새 지도 그림도 올려
        # 거부 이유가 그림·승인 해제 미확인이 아니라 저장소 상실인지 본다.
        self.central.update(slam='LIVE', map_id='slam-cs-saved', map_version='live')
        self.gate.update(armed=False, arm_id=None); self.report()
        self.gate.update(armed=True, arm_id='arm-3'); self.report()
        self.uploads += 1
        self.f.ingest_map('R', self.uploads, {'width': self.w, 'height': self.h, 'resolution': 0.05, 'origin_x': -2.0, 'origin_y': -2.0,
                                              'origin_yaw': 0.0, 'frame_id': 'map', 'map_id': 'slam-cs-saved', 'map_version': 'live'},
                          base64.b64encode(saved.png(self.w, self.h, self.cells)).decode())
        self.report()
        self.assertEqual(self.view()['state'], 'NONE')                       # 실시간 지도 보고는 저장소와 무관
        self.assertEqual(self.f.saved_map_block('R'), 'SAVED_MAP_REGISTRY_UNAVAILABLE')
        self.assertEqual(self.code(self.mission('lost-live', map_id='slam-cs-saved', map_version='live')), 'saved_map_not_ready')

    def test_verification_and_localization_lost_together_still_cancel_and_disarm(self):
        self.ready(); self.running_mission()
        self.set_status('UNVERIFIED')
        self.central.update(localization='UNCONFIRMED')
        delivered = self.report()['commands']
        self.assertEqual(self.view()['state'], 'MAP_UNVERIFIED')                    # 위치추정 상태보다 지도 무효가 먼저다
        self.assertEqual([c['type'] for c in delivered if c['type'] == 'cancel_mission'], ['cancel_mission'])
        self.assertEqual(len(self.disarm_commands()), 1)

    def test_lookup_exception_does_not_stop_cancel_or_disarm(self):
        self.ready(); self.running_mission()

        def broken(*a):
            raise RuntimeError('database is locked')
        self.f._registry_location = broken
        delivered = self.report()['commands']
        self.assertEqual(self.view()['state'], 'REGISTRY_UNAVAILABLE')
        self.assertEqual([c['type'] for c in delivered if c['type'] == 'cancel_mission'], ['cancel_mission'])
        self.assertEqual(len(self.disarm_commands()), 1)

    def test_disarm_failure_keeps_driving_closed_even_after_reverification(self):
        self.ready(); self.running_mission()
        self.set_status('UNVERIFIED')
        delivered = self.report()['commands']
        navigate = self.commands('navigate_to_pose')[0]['command_id']
        disarm = [c for c in delivered if c['type'] == 'distributed_op'][0]['command_id']
        self.ack(navigate, 'CANCELED')
        self.ack(disarm, 'FAILED', 'NO_STATE_EVIDENCE_TIMEOUT')
        self.set_status('VERIFIED'); self.report(); self.report()
        self.assertEqual(self.view()['state'], 'READY')
        self.assertTrue(self.f.map_stop_pending('R'))
        self.assertIn('SAVED_MAP_STOP_UNCONFIRMED', self.f.robot_view(self.f.robots['R'])['distributed']['block_reasons'])
        self.assertEqual(self.code(self.attempt()), 'saved_map_not_ready')
        self.assertEqual(self.code(self.op('arm')), 'saved_map_not_ready')
        self.assertEqual(len(self.disarm_commands()), 2)                               # 결과 뒤 한 번 더, 겹치지 않게
        self.stop_requests_pass()
        self.gate.update(armed=False, arm_id=None); self.report()                      # 게이트의 현재 보고가 해제를 확인
        self.assertFalse(self.f.map_stop_pending('R'))
        self.assertEqual([c for c in self.commands('distributed_op') if '"arm"' in c['payload_json']], [])   # 자동 arm 없음
        self.assertEqual(len(self.commands('navigate_to_pose')), 1)
        self.assertEqual(self.op('arm')[0], 202)                                       # 새 승인은 운영자가

    def test_unconfirmed_stop_stays_closed_after_a_server_restart(self):
        self.ready(); self.running_mission()
        self.set_status('UNVERIFIED'); self.report()
        self.set_status('VERIFIED')
        restarted = Fleet(self.f.db, self.f.cfg)
        restarted.map_registry = self.fixture.reg
        self.assertEqual(restarted.saved_map_block('R'), 'SAVED_MAP_STOP_UNCONFIRMED')    # 재시작만으로 풀리지 않는다
        restarted.hello('R', {'boot_id': 'a1', 'protocol_version': 2, 'safety_contract_version': 1})
        restarted.reconcile('R', 'a1', {}, dict(self.execution))
        restarted.ingest_state('R', 1, self.state(), 'a1')                                # 게이트는 아직 armed
        self.assertTrue(restarted.map_stop_pending('R'))
        self.gate.update(armed=False, arm_id=None); self.central.update(report_age_s=60)
        restarted.ingest_state('R', 2, self.state(), 'a1')                                # 낡은 armed=False는 확인이 아니다
        self.assertTrue(restarted.map_stop_pending('R'))
        self.central.update(report_age_s=0)
        restarted.ingest_state('R', 3, self.state(), 'a1')                                # 지금의 보고로 새로 확인
        self.assertFalse(restarted.map_stop_pending('R'))
        self.assertEqual([c for c in self.commands('distributed_op') if '"arm"' in c['payload_json']], [])

    def test_arm_accepted_then_revoked_is_not_delivered(self):
        self.ready()
        self.gate.update(armed=False, arm_id=None); self.report()
        status, body = self.op('arm')
        self.assertEqual(status, 202, body)
        self.set_status('REVOKED')
        delivered = self.report()['commands']
        self.assertEqual([c for c in delivered if c['command_id'] == body['command_id']], [])
        row = self.rows('commands', "command_id='%s'" % body['command_id'])[0]
        self.assertEqual(row['status'], 'REJECTED')

    def test_unknown_quarantine_status_is_refused(self):
        self.ready()
        self.f._map_quarantined = lambda mvid: None
        self.report(); self.refused('REGISTRY_MAP_QUARANTINED')

    def test_live_report_must_match_the_current_central_session(self):
        good = dict(central_session='cs-1', map_id='slam-cs-1', map_version='live', slam='LIVE')
        self.central.update(good); self.report()
        self.assertEqual(self.view()['state'], 'NONE')                                 # 대조
        for change in ({'map_id': 'slam-old'}, {'map_id': 'floor-a'}, {'map_version': 'v1'}, {'map_version': None},
                       {'central_session': 'cs-2'}, {'central_session': None}, {'slam': True}, {'slam': 'Live'}):
            self.central.update(dict(good, **change)); self.report()
            self.assertEqual(self.view()['state'], 'LIVE_MAP_UNCONFIRMED', change)
            self.assertNotEqual(self.op('mapping_start')[0], 202, change)

    def test_saved_map_cannot_be_selected_or_cleared_while_mapping(self):
        for mapping in ('RUNNING', 'PAUSE_REQUESTED', 'PAUSED', 'STOP_REQUESTED'):
            self.gate['mapping'] = mapping; self.report()
            self.assertEqual(self.code(self.select()), 'mapping_active', mapping)
            self.assertEqual(self.code(self.select(action='clear')), 'mapping_active', mapping)
        self.gate['mapping'] = 'STOPPED'; self.report()
        self.assertEqual(self.select()[0], 202)


class SingleConfigurationSafety(unittest.TestCase):
    """단일 구성(safety.py): 기존 안전 문맥 fixture(양성 대조)에 시험 전용 Registry 모의와 불러오기 기록을 더한다."""

    def setUp(self):
        self.t = single.Tests('test_old_agent_blocked'); self.t.setUp(); self.addCleanup(self.t.tearDown)
        self.f = self.t.f
        getattr(self.f, 'd8_detach', lambda: None)()                          # 옛 시험의 합성 전제를 걷고 아래의 모의 저장소를 쓴다
        self.f.robots['r']['agent'].update(mode='sim', simulated=True)         # 모의 환경임을 밝힌다
        self.mvid = self.f.robots['r']['state']['map_version_id']
        self.row, self.quarantined, self.intact = {'verification_status': 'VERIFIED', 'pgm_sha256': 'h' * 64}, False, True
        self.loaded = {'map_version_id': self.mvid, 'pgm_sha256': 'h' * 64}
        self.f.single_config_is_real = lambda robot: False                    # 시험 파일에서만 시뮬레이션으로 지정
        self.f.map_proof_problem = lambda mvid, scope=None: None              # 모의 저장소: 승인 근거는 test_d8_map_approval에서 본다
        self.f.map_registry = object()
        self.f._map_row = self.lookup
        self.f._map_quarantined = lambda mvid: self.quarantined
        self.f._map_integrity_ok = lambda mvid: self.intact
        self.f._nav_load = lambda robot: self.loaded

    def lookup(self, mvid):
        if isinstance(self.row, Exception):
            raise self.row
        return self.row

    def allowed(self):
        self.f.robots['r']['state_ts'] = time.time()
        return self.f.safety_context('r') is not None

    def test_only_a_current_verified_unquarantined_intact_entry_passes(self):
        good = self.row
        self.assertTrue(self.allowed())                                       # 대조
        for status in ('UNVERIFIED', 'REVOKED', 'REJECTED', 'NEW', None):
            self.row = dict(good, verification_status=status); self.assertFalse(self.allowed(), status)
        for row in (None, RuntimeError('registry down')):
            self.row = row; self.assertFalse(self.allowed(), repr(row))
        self.row = good
        for quarantined in (True, None):
            self.quarantined = quarantined; self.assertFalse(self.allowed(), quarantined)
        self.quarantined, self.intact = False, False
        self.assertFalse(self.allowed())
        self.intact = True; self.assertTrue(self.allowed())

    def test_loaded_map_hash_must_match_the_registry(self):
        for loaded in (None, {}, dict(self.loaded, pgm_sha256='x' * 64), dict(self.loaded, pgm_sha256=None),
                       dict(self.loaded, map_version_id='other')):
            self.loaded = loaded; self.assertFalse(self.allowed(), loaded)

    def test_agent_claim_alone_does_not_open_saved_map_driving(self):
        """제품 판정은 Agent의 자기 보고(sim·simulated)를 시뮬레이션 근거로 보지 않고, 실차는 검증 자료만으로 열리지 않는다."""
        self.assertTrue(self.allowed())                                       # 대조: 시험 지정
        del self.f.single_config_is_real
        for agent in ({'mode': 'sim', 'simulated': True}, {'mode': 'mock', 'simulated': True}, {'mode': 'real', 'simulated': False}):
            self.f.robots['r']['agent'].update(agent)
            self.assertFalse(self.allowed(), agent)
            self.assertEqual(self.f.safety_context_reasons['r']['reason'], 'MAP_VERIFICATION_NOT_REAL_SITE', agent)

    def test_without_any_registry_driving_is_refused(self):
        self.f._map_registry, self.f._map_registry_attached = None, False      # 처음부터 저장소 없는 구성
        self.assertFalse(self.allowed())
        self.assertEqual(self.f.safety_context_reasons['r']['reason'], 'MAP_REGISTRY_REQUIRED')

    def test_registry_lost_after_attachment_is_refused(self):
        self.assertTrue(self.allowed())
        self.f.map_registry = None
        self.assertFalse(self.allowed())


class Guide(unittest.TestCase):
    """방문객 안내도 Registry의 지금 상태를 따른다."""

    def setUp(self):
        self.fixture = baseline.Guide(); self.fixture.setUp(); self.addCleanup(self.fixture.tearDown)
        self.f, self.reg, self.mvid = self.fixture.f, self.fixture.reg, self.fixture.mv['map_version_id']

    def status(self, value):
        self.reg.x('UPDATE map_versions SET verification_status=? WHERE map_version_id=?', (value, self.mvid))

    def test_guide_destination_closes_with_the_map(self):
        destination = self.fixture.dest()
        row = self.f.db.one('SELECT * FROM guide_destinations WHERE destination_id=?', (destination['destination_id'],))
        self.assertIsNone(self.f._map_block(row)[0])
        self.status('UNVERIFIED')
        self.assertEqual(self.f._map_block(row)[0], 'MAP_NOT_VERIFIED')


if __name__ == '__main__':
    unittest.main()
