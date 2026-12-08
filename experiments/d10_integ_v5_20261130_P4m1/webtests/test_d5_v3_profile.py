"""SP1 안전 프로파일과 웹 API 계약: 실제 HTTP 처리기·Fleet → Agent 어댑터 코드 → 실제 게이트 판정 코드.

모의 범위는 test_d5_v2_mapping_chain과 같다(ROS·DDS·Nav2·Edge·Watchdog 프로세스 없음, 'unit' 수준). 확인하는 것:
  - 게이트 기본값(real_drive)과 구동 없는 프로파일에서는 웹의 arm·임무·맵핑 시작이 열리지 않는다.
  - 안전 증거가 사라지면 승인이 풀리고, 증거가 돌아와도 이전 맵핑·임무·승인이 스스로 되살아나지 않는다.
  - 화면용 상태가 게이트의 차단 사유를 그대로 전달한다.
"""
import unittest

import test_d5_proposal_merged as proposal
import test_d5_v2_mapping_chain as chain
import test_d5_web_contract as web

u, Policy = proposal.u, proposal.Policy


class ProfileChain(chain.Chain):
    policy = Policy(profile='mock')
    evidence_over: dict = {}

    def setUp(self):
        self.evidence_over = {}
        policy = self.policy
        original = chain.GoalGate
        chain.GoalGate = lambda: proposal._Gate(policy)          # 이 클래스의 게이트만 프로파일을 바꾼다
        try:
            super().setUp()
        finally:
            chain.GoalGate = original

    def gate_input(self):
        state = super().gate_input()
        state['edge'].update(self.evidence_over)
        return state

    def view(self):
        return self.f.robot_view(self.f.robots['R'])['distributed']


class DefaultRealDriveRejectsMockEvidence(ProfileChain):
    policy = Policy()                                            # 매개변수를 주지 않은 게이트 = real_drive

    def test_arm_mission_and_mapping_stay_closed(self):
        status, body = self.op('arm')
        self.assertEqual(status, 202, body)
        view_url = f"/api/v1/robots/R/distributed-op/{body['command_id']}"
        self.step(3)
        # 증거가 맞지 않으면 게이트는 arm_timeout(3 s)까지 기다린다. 그동안에도 승인·성공이 아니다.
        self.assertIsNone(self.g.arm)
        self.assertNotEqual(self.request('GET', view_url)[1]['status'], 'SUCCEEDED')
        self.assertEqual(self.code(self.mission(key='while-pending')), 'central_goal_gate_not_ready')
        self.step(int(self.g.p.arm_timeout / 0.2) + 3)
        result = self.request('GET', view_url)[1]
        self.assertEqual(result['status'], 'FAILED', result)
        self.assertIsNone(self.g.arm)
        self.assertIn('EDGE_PROFILE_MISMATCH', self.g.last_reject)
        self.assertEqual(self.code(self.mission()), 'central_goal_gate_not_ready')
        self.assertEqual(self.code(self.op('mapping_start')), 'drive_blocked')
        view = self.view()
        self.assertFalse(view['motion_allowed'])
        self.assertTrue(any('EDGE_PROFILE_MISMATCH' in r for r in view['block_reasons']), view['block_reasons'])


class NoDriveProfile(ProfileChain):
    policy = Policy(profile='real_no_drive')

    def test_connection_check_profile_never_arms(self):
        self.assertEqual(self.operate('arm')[1]['status'], 'FAILED')
        self.assertFalse(self.view()['motion_allowed'])
        self.assertTrue(any('PROFILE_NO_DRIVE' in r for r in self.view()['block_reasons']))


class EvidenceLossAndRecovery(ProfileChain):
    def start_mapping(self):
        self.assertEqual(self.operate('arm')[1]['status'], 'SUCCEEDED')
        self.assertEqual(self.operate('mapping_start')[1]['status'], 'SUCCEEDED')
        self.assertEqual(self.mapping(), 'RUNNING')

    def assert_stopped_and_closed(self, reason):
        # [V4] 정지 요청 뒤 0.6 s: 승인과 주행은 즉시 닫히지만, 요청 전에 쌓인 정지 시간(모의값 2 s)으로 정지를 확인하지 않는다.
        self.step(3)
        self.assertEqual(self.mapping(), 'PAUSE_REQUESTED')
        for _ in range(2):                                       # 확인 전과 확인 뒤 모두 같은 차단 조건을 본다
            self.assertIsNone(self.g.arm)
            self.assertIn(reason, self.g.last_invalidation)
            view = self.view()
            self.assertFalse(view['motion_allowed'], view)
            self.assertFalse(view['drive_authority'])
            self.step(5)                                         # 요청 뒤 관측한 정지가 1.0 s를 넘는다
        self.assertEqual(self.mapping(), 'PAUSED')

    def assert_no_automatic_resume(self):
        self.evidence_over = {}
        self.step(6)
        self.assertIsNone(self.g.arm)
        self.assertEqual(self.mapping(), 'PAUSED')
        self.assertFalse(self.view()['motion_allowed'])
        self.assertEqual(self.code(self.op('mapping_resume')), 'drive_blocked')

    def test_stale_watchdog_stops_mapping_and_does_not_resume(self):
        self.start_mapping()
        self.evidence_over = {'watchdog': u.watchdog(age_s=5.0)}
        self.assert_stopped_and_closed('EDGE_WATCHDOG_STATUS_STALE')
        self.assert_no_automatic_resume()

    def test_safety_gate_latch_stops_mapping_and_does_not_resume(self):
        self.start_mapping()
        self.evidence_over = {'safety': u.safety(state='STALL_LATCHED', safety_state='STALL_LATCHED', cmd_blocked=True,
                                                 fault_latched=True, not_ready=[])}
        self.assert_stopped_and_closed('EDGE_SAFETY_BLOCKED')
        self.assert_no_automatic_resume()

    def test_watchdog_trip_changes_generation_and_voids_old_approval(self):
        self.start_mapping()
        self.evidence_over = {'watchdog': u.watchdog(trips=1)}   # 증거 자체는 정상, 세대만 바뀜
        self.assert_stopped_and_closed('SAFETY_GENERATION_CHANGED')
        self.assertEqual(self.code(self.op('mapping_resume')), 'drive_blocked')

    def test_operator_must_arm_again_then_resume(self):
        self.start_mapping()
        self.evidence_over = {'watchdog': u.watchdog(age_s=5.0)}
        self.step(3)
        self.evidence_over = {}
        self.step(3)
        self.assertEqual(self.operate('arm')[1]['status'], 'SUCCEEDED')
        self.assertEqual(self.mapping(), 'PAUSED')                # 새 승인만으로는 재개하지 않는다
        self.assertEqual(self.operate('mapping_resume')[1]['status'], 'SUCCEEDED')
        self.assertEqual(self.mapping(), 'RUNNING')


class ArmedButNewGoalBlocked(ProfileChain):
    """승인은 유지되지만(지속 기준) 새 목표는 거부되는 구간(승인 기준). 게이트의 거부가 최종이어야 한다."""

    def test_stall_pending_keeps_arm_but_gate_rejects_new_goal(self):
        self.assertEqual(self.operate('arm')[1]['status'], 'SUCCEEDED')
        self.evidence_over = {'safety': u.safety(state='STALL_PENDING', not_ready=[])}
        self.step(2)
        self.assertIsNotNone(self.g.arm)
        actions = self.g.request(proposal.request('during-pending'), self.clock)
        outcome = proposal.outcome(actions, 'during-pending')
        self.assertEqual(outcome[0], 'REJECTED', actions)
        self.assertIn('EDGE_SAFETY_BLOCKED:STALL_PENDING', outcome[1])
        self.assertIsNone(self.g.goal)


if __name__ == '__main__':
    unittest.main()
