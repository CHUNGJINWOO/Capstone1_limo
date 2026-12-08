"""[D8 S1] 임무 유형별 승인(2026-11-30 사용자 결정): 신규 맵핑 / 저장 지도 주행 / Pose Graph 복구. 소켓·ROS 없음.

Central·Agent 보고는 모의이고 VERIFIED는 임시 DB의 합성 자료(근거 method 'unit', 실차 근거 아님)다. Gazebo·실제 맵핑은 확인하지 않는다.
"""
import json
import unittest

import test_d5_v2_map as saved
import test_phase5_guide as guide
import test_web_mapping_session as session
from fleet_server.service import ApiError


class DistributedNewMapping(saved.Saved):
    """신규 자동 맵핑은 Map Registry 유무와 무관하게 실시간 지도·arm 조건으로 승인한다."""

    def without_registry(self, ever_attached):
        keep = self.fixture.reg
        self.fixture.reg = None
        self.f.map_registry = None
        if not ever_attached:
            self.f._map_registry, self.f._map_registry_attached = None, False
        self.addCleanup(setattr, self.fixture, 'reg', keep)
        self.report()

    def check_new_mapping(self, ever_attached):
        self.gate.update(armed=False, arm_id=None); self.without_registry(ever_attached)
        self.assertEqual(self.view()['state'], 'NONE')
        self.assertEqual(self.op('arm')[0], 202)
        self.gate.update(armed=True, arm_id='arm-2'); self.report()
        self.assertEqual(self.code(self.select()), 'map_registry_unavailable')   # 맵핑 요청 전에 확인(진행 중 사유와 섞지 않는다)
        self.assertEqual(self.op('mapping_start')[0], 202)

    def test_new_mapping_without_a_registry(self):
        self.check_new_mapping(ever_attached=False)

    def test_new_mapping_after_the_registry_is_lost(self):
        self.check_new_mapping(ever_attached=True)

    def test_new_mapping_still_needs_a_current_live_map_report(self):
        self.without_registry(False)
        keep = dict(self.central)

        def restore():
            self.central.clear(); self.central.update(keep); self.report()
        for change in ({'slam': None}, {'map_version': 'v1'}, {'report_age_s': 60}):
            self.central.update(change); self.report()
            self.assertNotEqual(self.op('mapping_start')[0], 202, change)
            restore()
        self.assertFalse(self.f.map_stop_pending('R'))                     # 보고 공백·이름 불일치만으로는 승인 해제를 요청하지 않는다
        self.central.update(slam='SAVED_MAP'); self.report()
        self.assertNotEqual(self.op('mapping_start')[0], 202)
        restore()                                                          # 실시간 보고로 돌아와도 승인 해제 확인 전에는 차단
        self.assertEqual(self.f.motion_map_block('R'), 'SAVED_MAP_STOP_UNCONFIRMED')
        self.assertNotEqual(self.op('mapping_start')[0], 202)
        self.gate.update(armed=False, arm_id=None); self.report()
        self.gate.update(armed=True, arm_id='arm-2'); self.report()
        self.assertEqual(self.op('mapping_start')[0], 202)                 # 대조: 해제 확인 뒤 새 승인

    def test_saved_map_mode_without_a_registry_is_refused(self):
        self.without_registry(False)
        self.central.update(slam='SAVED_MAP', map_id='floor-x', map_version='v1', localization='CONFIRMED'); self.report()
        self.assertEqual(self.code(self.op('arm')), 'saved_map_not_ready')
        self.assertNotEqual(self.mission('nr', map_id='floor-x', map_version='v1')[0], 201)
        self.assertEqual(self.rows('missions'), [])


class RealEnvironmentEvidence(saved.Saved):
    """실차(또는 프로파일을 알 수 없는) 환경은 검증 자료의 값만으로 열리지 않는다."""

    def profile(self, name):
        if name is None:
            self.gate.pop('safety_profile', None)
        else:
            self.gate['safety_profile'] = {'profile': name, 'drive_allowed_by_profile': True, 'required': [], 'evidence': {}}
        self.report()

    def test_unit_evidence_is_refused_outside_simulation(self):
        for name in ('real_drive', 'real_no_drive', 'something', None):
            self.profile(name)
            self.assertEqual(self.code(self.select()), 'map_verification_not_real_site', name)
        for name in ('mock', 'gazebo'):
            self.profile(name)
            self.assertEqual(self.select()[0], 202, name)                   # 대조
            self.select(action='clear'); self.report()

    def test_scope_value_alone_never_opens_a_real_profile(self):
        self.fixture.reg.x('UPDATE map_versions SET verification_evidence_json=? WHERE map_version_id=?',
                           (json.dumps({'method': 'unit', 'scope': 'REAL_SITE'}), self.mvid))
        self.profile('real_drive')
        self.assertEqual(self.code(self.select()), 'map_verification_not_real_site')

    def test_profile_turning_real_closes_a_selected_map(self):
        self.select(); self.apply()
        self.assertEqual(self.view()['state'], 'READY')
        self.profile('real_drive')
        self.assertEqual(self.view()['state'], 'MAP_VERIFICATION_NOT_REAL_SITE')
        self.assertEqual(self.code(self.go('real')), 'saved_map_not_ready')


class SingleMappingAndRecovery(unittest.TestCase):
    def test_new_mapping_runs_without_a_map_registry(self):
        t = session.MappingSessionTests('test_full_lifecycle_and_http_acceptance_vs_result')
        t.setUp()
        self.assertIsNone(t.f.map_registry)
        t.start()                                                          # START → MAPPING (기존 단언)

    def test_continue_map_needs_anchor_and_restore_evidence(self):
        t = session.PlanAndLineageTests('test_continue_map_gates')
        t.setUp(); self.addCleanup(t.tearDown)
        t.f.robots['R'] = {'agent': {'mapping_continue': True},
                           'state': {'mapping_localization': {'status': 'CONFIRMED', 'map_version_id': t.with_graph}}}
        body = {'mode': 'CONTINUE_MAP', 'parent_map_version_id': t.with_graph}
        self.assertEqual(t.code(body), 'recovery_evidence_unavailable')
        t.reg.x('UPDATE map_versions SET verification_status=? WHERE map_version_id=?', ('VERIFIED', t.with_graph))
        self.assertEqual(t.code(body), 'recovery_evidence_unavailable')      # 지도 VERIFIED는 복구 근거가 아니다
        self.assertEqual(t.f._start_plan('R', {})['mode'], 'NEW_MAP')        # 대조: 신규 맵핑은 가능
        t.f.map_registry = None
        self.assertEqual(t.f._start_plan('R', {})['mode'], 'NEW_MAP')


class SavedMapLoad(unittest.TestCase):
    """단일 구성의 저장 지도 불러오기: VERIFIED만. UNVERIFIED는 위치추정 시험용으로도 불러오지 않는다."""

    def setUp(self):
        self.g = guide.Guide(); self.g.setUp(); self.addCleanup(self.g.tearDown)
        self.f = self.g.f
        self.f.robots['R']['agent'].update(mode='sim', simulated=True)
        self.lease = self.f.lease_view('R')

    def load(self, version):
        return self.f._nav_request_load('R', 'operator', {'map_version_id': version['map_version_id']}, self.lease)

    def declare_simulation(self):
        self.f.single_config_is_real = lambda robot: False                    # 시험 파일에서만

    def refusal(self, version):
        with self.assertRaises(ApiError) as caught:
            self.load(version)
        self.assertEqual(caught.exception.code, 'map_not_verified')
        return caught.exception.message

    def test_unverified_map_cannot_be_loaded(self):
        self.declare_simulation()
        self.assertIn('MAP_NOT_VERIFIED', self.refusal(self.g.unv))

    def test_verified_status_without_approval_proof_does_not_load(self):
        self.declare_simulation()
        self.g.reg.verify_map_version(self.g.unv['map_version_id'], status='VERIFIED', evidence={'method': 'x'}, actor='t',
                                      actor_role='admin', reason='unit')       # 상태 글자만 VERIFIED(승인 근거 없음)
        self.assertIn('MAP_VERIFICATION_UNPROVEN', self.refusal(self.g.unv))

    def test_agent_claim_alone_does_not_load_a_saved_map(self):
        self.assertIn('MAP_VERIFICATION_NOT_REAL_SITE', self.refusal(self.g.mv))

    def test_control_verified_map_loads_when_the_test_declares_simulation(self):
        self.declare_simulation()
        self.load(self.g.mv)


if __name__ == '__main__':
    unittest.main()
