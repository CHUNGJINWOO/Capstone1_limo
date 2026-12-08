"""[D8 S1] V3e 재현 근거. **V3e에 있는 인터페이스만** 써서 안전 결과(접수 코드·명령 행)를 단언한다.

수정 전 V3e에서는 Gap 시험이 의도한 안전 조건 때문에 AssertionError로 실패해야 하고(가져오기 오류·없는 API가 아니라), Control 시험은 통과한다.
후보에서는 전부 통과해야 한다. 소켓·ROS 없음, Central 보고는 모의, VERIFIED는 임시 DB의 합성 자료. Fleet 서버가 명령을 내보내는 데까지만 본다.
"""
import time
import unittest

import test_d5_v2_map as saved
import test_safety_context_v1 as single


class Repro(saved.Saved):
    def status(self, value):
        self.fixture.reg.x('UPDATE map_versions SET verification_status=? WHERE map_version_id=?', (value, self.mvid))

    def applied(self):
        self.select(); self.apply()

    def force_saved_mode(self):
        """선택이 받아들여지면 그대로 적용하고, 거부되면 Central을 그 지도의 저장 지도 모드로 띄운 상황을 만든다."""
        if self.f.central_map_selection('R'):
            self.apply()
        else:
            self.central.update(slam='SAVED_MAP', map_id=self.mvid, map_version='v-any', localization='CONFIRMED'); self.report()

    def rows_of(self, kind):
        return self.rows('commands', "type='%s'" % kind)

    def accepted(self, response):
        return response[0] in (200, 201, 202)


class Gap(Repro):
    def test_unverified_map_must_not_be_selected_driven_or_armed(self):
        self.status('UNVERIFIED'); selection = self.select(); self.force_saved_mode()
        mission, arm = self.go('g1'), self.op('arm')
        self.assertEqual((self.accepted(selection), self.accepted(mission), self.accepted(arm), len(self.rows_of('navigate_to_pose'))),
                         (False, False, False, 0), (selection, mission, arm))

    def test_revoked_after_ready_must_not_accept_a_mission(self):
        self.applied(); self.status('REVOKED'); self.report()
        mission = self.go('g2')
        self.assertFalse(self.accepted(mission), mission)

    def test_revoked_between_admission_and_delivery_must_not_be_sent(self):
        self.applied()
        self.assertTrue(self.accepted(self.go('g3')))
        self.status('UNVERIFIED')
        sent = [c for c in self.report()['commands'] if c['type'] == 'navigate_to_pose']
        self.assertEqual(sent, [])

    def test_unverified_while_driving_must_request_cancel(self):
        self.applied()
        self.assertTrue(self.accepted(self.go('g4')))
        command = [c for c in self.report()['commands'] if c['type'] == 'navigate_to_pose'][0]
        self.ack(command['command_id'], 'ACCEPTED'); self.ack(command['command_id'], 'EXECUTING')
        self.status('UNVERIFIED'); self.report(); self.report()
        self.assertEqual(len(self.rows_of('cancel_mission')), 1)

    def test_clearing_the_selection_in_saved_mode_must_not_open_arm(self):
        self.applied()
        self.f.db.x('DELETE FROM meta WHERE k=?', (self.f._central_map_key('R'),)); self.report()
        arm = self.op('arm')
        self.assertFalse(self.accepted(arm), arm)

    def test_saved_mode_without_any_selection_must_not_accept_a_mission(self):
        self.central.update(slam='SAVED_MAP', map_id='floor-x', map_version='v1'); self.report()
        mission = self.mission('g6', map_id='floor-x', map_version='v1')
        self.assertFalse(self.accepted(mission), mission)


class Control(Repro):
    def test_verified_applied_map_accepts_and_sends_a_mission(self):
        self.applied()
        self.assertTrue(self.accepted(self.go('c1')))
        self.assertEqual(len([c for c in self.report()['commands'] if c['type'] == 'navigate_to_pose']), 1)

    def test_current_live_slam_map_accepts_a_mission(self):
        self.assertTrue(self.accepted(self.mission('c2')))

    def test_stop_direction_requests_are_accepted_on_an_unverified_map(self):
        self.status('UNVERIFIED'); self.select(); self.force_saved_mode()
        for op in ('mapping_pause', 'mapping_stop', 'disarm'):
            self.assertEqual(self.op(op)[0], 202, op)


class SingleConfigurationGap(unittest.TestCase):
    """단일 구성: Registry 조회는 V3e의 _map_row를 모의한다. V3e는 부르지 않으므로 문맥이 허용된다(허점)."""

    def setUp(self):
        self.t = single.Tests('test_old_agent_blocked'); self.t.setUp(); self.addCleanup(self.t.tearDown)
        self.f = self.t.f
        getattr(self.f, 'd8_detach', lambda: None)()
        self.f.map_registry = object()
        self.f._map_quarantined = lambda mvid: False

    def context(self, status):
        mvid = self.f.robots['r']['state']['map_version_id']
        self.f.robots['r']['agent'].update(mode='sim', simulated=True)
        self.f.single_config_is_real = lambda robot: False                    # 시험 파일에서만 시뮬레이션 지정(V3e는 쓰지 않음)
        self.f.map_proof_problem = lambda mvid, scope=None: None
        self.f._map_row = lambda mvid_: {'verification_status': status, 'pgm_sha256': 'h' * 64}
        self.f._map_integrity_ok = lambda mvid_: True
        self.f._nav_load = lambda robot: {'map_version_id': mvid, 'pgm_sha256': 'h' * 64}
        self.f.robots['r']['state_ts'] = time.time()
        return self.f.safety_context('r')

    def test_unverified_registry_entry_must_not_authorize(self):
        self.assertIsNotNone(self.context('VERIFIED'))                       # 대조
        self.assertIsNone(self.context('UNVERIFIED'))


if __name__ == '__main__':
    unittest.main(verbosity=2)
