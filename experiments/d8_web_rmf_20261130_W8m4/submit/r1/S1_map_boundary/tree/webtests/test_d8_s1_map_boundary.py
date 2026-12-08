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
        self.central.update(slam='LIVE', map_id='slam-new', map_version='live', central_session='cs-new'); self.report()
        self.uploads += 1                                                      # 새 실시간 지도 그림(그림 불일치가 아닌 지도 사유로 거부되는지 본다)
        self.f.ingest_map('R', self.uploads, {'width': self.w, 'height': self.h, 'resolution': 0.05, 'origin_x': -2.0, 'origin_y': -2.0,
                                              'origin_yaw': 0.0, 'frame_id': 'map', 'map_id': 'slam-new', 'map_version': 'live'},
                          base64.b64encode(saved.png(self.w, self.h, self.cells)).decode())
        self.report()
        self.refused('SELECTED_NOT_APPLIED')


class SingleConfigurationSafety(unittest.TestCase):
    """단일 구성(safety.py): 기존 안전 문맥 fixture(양성 대조 있음)에 Registry 판정만 모의로 더한다."""

    def setUp(self):
        self.t = single.Tests('test_old_agent_blocked'); self.t.setUp(); self.addCleanup(self.t.tearDown)
        self.f = self.t.f
        self.row, self.quarantined = {'verification_status': 'VERIFIED'}, False
        self.f.map_registry = object()
        self.f._map_row = self.lookup
        self.f._map_quarantined = lambda mvid: self.quarantined

    def lookup(self, mvid):
        if isinstance(self.row, Exception):
            raise self.row
        return self.row

    def allowed(self):
        self.f.robots['r']['state_ts'] = time.time()
        return self.f.safety_context('r') is not None

    def test_only_a_current_verified_unquarantined_entry_passes(self):
        self.assertTrue(self.allowed())                                       # 대조
        for row in ({'verification_status': v} for v in ('UNVERIFIED', 'REVOKED', 'REJECTED', 'NEW', None)):
            self.row = row; self.assertFalse(self.allowed(), row)
        for row in (None, RuntimeError('registry down')):
            self.row = row; self.assertFalse(self.allowed(), repr(row))
        self.row = {'verification_status': 'VERIFIED'}
        for quarantined in (True, None):
            self.quarantined = quarantined; self.assertFalse(self.allowed(), quarantined)
        self.quarantined = False; self.assertTrue(self.allowed())

    def test_without_a_registry_the_previous_behaviour_remains(self):
        self.f.map_registry = None
        self.assertTrue(self.allowed())                                       # 한계: Registry 없는 구성은 Agent 보고만 본다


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
