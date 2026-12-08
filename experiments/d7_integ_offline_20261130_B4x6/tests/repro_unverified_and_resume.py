"""[2026-11-30 Claude-03] V3e 안전 경계 두 건의 오프라인 재현(동결본은 읽기만, ROS·소켓 없음, Central 보고는 모의).
통과(OK)는 '적힌 동작이 V3e에서 그대로 관찰됨'이라는 뜻이다. **제품이 안전하다는 PASS가 아니다.** GAP으로 끝나는 시험의 OK는 허점이 재현됐다는 뜻이다.
A. 저장 지도의 검증 상태만 바꿔 준비 상태, arm, 임무 접수, navigate_to_pose 명령이 Agent로 나가는지 본다. 확인 범위는 Fleet 서버까지다(Agent·Central 게이트·바퀴는 시험하지 않음).
B. 게이트 코어가 정지를 확인하기 전(PAUSE_REQUESTED·STOP_REQUESTED)에 RESUME·START를 받는지 본다(실제 주행 출력은 시험하지 않음)."""
import os, sys, unittest
from pathlib import Path
V3E = Path(os.environ.get('D7_BASE', Path(__file__).resolve().parents[2] / 'd5_integ_v3e_20261130_S7c5'))
FC = V3E / 'candidate/fleet_control'
sys.path[:0] = [str(p) for p in (FC / 'server', FC / 'agent/limo_robot_agent', FC / 'rmf_adapter', FC / 'tests', V3E / 'webtests',
                                 V3E / 'candidate/gate', V3E / 'candidate/edge_link', V3E / 'tests')]
import test_d5_unit as u                                             # noqa: E402
import test_d5_v2_map as base                                        # noqa: E402


class MapBoundary(base.Saved):
    def status_now(self):
        return self.fixture.reg.get_map_version(self.mvid)['verification_status']

    def set_status(self, want):
        """임시 DB에서 이 지도의 검증 상태 값만 바꾼다(제품의 승격·폐기 절차를 시험하는 것이 아니다. 해시와 파일은 그대로)."""
        reg = self.fixture.reg
        with reg.transaction():
            reg.x('UPDATE map_versions SET verification_status=? WHERE map_version_id=?', (want, self.mvid))
        self.assertEqual(self.status_now(), want)

    def reach_dispatch(self, select=True):
        if select:
            self.assertEqual(self.select()[0], 202)
            self.apply()
        arm = self.op('arm')[0]
        status, body = self.go()
        sent = [c for c in self.report()['commands'] if c['type'] == 'navigate_to_pose']
        return self.view()['state'], arm, status, len(sent), body

    def test_control_verified_reaches_dispatch(self):
        self.set_status('VERIFIED')
        state, arm, status, sent, body = self.reach_dispatch()
        print('VERIFIED control: state=%s arm_http=%s mission_http=%s navigate_commands_sent=%d' % (state, arm, status, sent), flush=True)
        self.assertEqual((state, status, sent), ('READY', 201, 1), body)

    def test_control_same_map_without_localization_is_refused(self):     # 시험 구성이 항상 통과하는 것이 아님을 보여 주는 대조
        self.set_status('VERIFIED')
        self.select(); self.apply(localized=False)
        self.assertEqual(self.code(self.go()), 'saved_map_not_ready')
        self.assertEqual(self.rows('missions'), [])

    def test_unverified_map_reaches_dispatch_GAP(self):
        self.set_status('UNVERIFIED')
        state, arm, status, sent, body = self.reach_dispatch()
        print('UNVERIFIED: state=%s arm_http=%s mission_http=%s navigate_commands_sent=%d' % (state, arm, status, sent), flush=True)
        self.assertEqual((state, status, sent), ('READY', 201, 1), body)
        self.assertEqual(self.status_now(), 'UNVERIFIED')

    def test_verification_lost_after_selection_still_dispatches_GAP(self):
        self.set_status('VERIFIED')
        self.assertEqual(self.select()[0], 202); self.apply()
        self.set_status('UNVERIFIED')
        status, body = self.go()
        sent = [c for c in self.report()['commands'] if c['type'] == 'navigate_to_pose']
        print('VERIFIED at select, UNVERIFIED before mission: mission_http=%s navigate_commands_sent=%d' % (status, len(sent)), flush=True)
        self.assertEqual((status, len(sent)), (201, 1), body)

    def test_saved_mode_without_selection_is_not_blocked_by_map_check_GAP(self):
        self.set_status('UNVERIFIED')
        self.select(); self.apply()
        self.assertEqual(self.select(action='clear')[0], 202)
        self.report()
        print('saved map applied, selection cleared: state=%s saved_map_block=%s' % (self.view()['state'], self.f.saved_map_block('R')), flush=True)
        self.assertEqual((self.view()['state'], self.f.saved_map_block('R')), ('NONE', None))


class ResumeBoundary(unittest.TestCase):
    def setUp(self):
        self.g, self.t = u.GoalGate(), 1.0
        self.g.update(u.state(), self.t); self.g.arm_request('admin', 'c1', self.t); self.g.update(u.state(), self.t)
        self.assertIn(('explore', True), self.g.mapping_op('start', self.t))

    def request(self, op, state):
        self.g.mapping_op(op, self.t); self.t += 0.2
        self.g.update(u.state(motion={'stationary_s': 0.0}), self.t)      # 아직 움직이는 중: 정지 증거 없음
        self.assertEqual(self.g.mapping, state)

    def test_resume_before_stop_confirmed_GAP(self):
        self.request('pause', 'PAUSE_REQUESTED')
        a = self.g.mapping_op('resume', self.t)
        print('RESUME in PAUSE_REQUESTED while moving: explore_on=%s state=%s' % (('explore', True) in a, self.g.mapping), flush=True)
        self.assertIn(('explore', True), a); self.assertEqual(self.g.mapping, 'RUNNING')

    def test_start_before_stop_confirmed_GAP(self):
        for op, state in (('pause', 'PAUSE_REQUESTED'), ('stop', 'STOP_REQUESTED')):
            self.request(op, state)
            a = self.g.mapping_op('start', self.t)
            print('START in %s while moving: explore_on=%s state=%s' % (state, ('explore', True) in a, self.g.mapping), flush=True)
            self.assertIn(('explore', True), a); self.assertEqual(self.g.mapping, 'RUNNING')

    def test_control_resume_after_stop_is_refused(self):                  # 거부가 동작하는 조건도 있음을 보여 주는 대조
        self.g.mapping_op('stop', self.t); self.t += 1.2
        self.g.update(u.state(motion={'stationary_s': 1.2}), self.t)
        self.assertEqual(self.g.mapping, 'STOPPED')
        a = self.g.mapping_op('resume', self.t)
        self.assertNotIn(('explore', True), a); self.assertIn('NOT_PAUSED', str(a))


def load_tests(loader, tests, pattern):                                  # import한 기존 시험은 빼고 이 파일의 시험만 실행
    s = unittest.TestSuite()
    for c in (MapBoundary, ResumeBoundary):
        s.addTests(loader.loadTestsFromTestCase(c))
    return s


if __name__ == '__main__':
    unittest.main(verbosity=2)
