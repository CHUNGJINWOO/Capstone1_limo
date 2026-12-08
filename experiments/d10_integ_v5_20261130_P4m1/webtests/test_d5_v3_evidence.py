"""안전 증거의 서버 전달·추가 거부, 선택 지도의 건물·층 표시, 방문객 안내 가능 판정. 소켓·ROS 없음(Central·Agent 보고는 모의 또는
게이트 판정 코드). 여기의 PASS는 서버 계약의 근거이며 로봇 동작의 근거가 아니다."""
import time
import unittest

import test_d5_v2_guide as guide
import test_d5_v2_map as saved
import test_d5_v3_profile as profile
import test_d5_web_contract as web
from fleet_server.distributed_gate import new_goal_block, safety_profile_view

u = profile.u


def evidence(**over):
    items = {'clock': 'OK', 'safety': 'OK', 'watchdog': 'OK', 'edge_gate_watch': 'OK', 'declared': 'OK', 'sim_clock': 'NOT_REQUIRED'}
    items.update(over)
    return {'profile': 'mock', 'drive_allowed_by_profile': True,
            'required': ['clock', 'safety', 'watchdog', 'edge_gate_watch', 'declared'], 'evidence': items}


class Sanitize(unittest.TestCase):
    def test_malformed_report_is_not_shown_or_judged(self):
        for bad in (None, 'x', {}, {'profile': 1, 'required': [], 'evidence': {}}, {'profile': 'mock', 'required': 'safety', 'evidence': {}}):
            self.assertIsNone(safety_profile_view({'safety_profile': bad}), bad)
            self.assertIsNone(new_goal_block({'safety_profile': bad}), bad)

    def test_missing_required_item_blocks_and_values_are_bounded(self):
        report = evidence()
        del report['evidence']['watchdog']
        self.assertEqual(new_goal_block({'safety_profile': report}), 'NEW_GOAL_EVIDENCE:watchdog:EVIDENCE_MISSING')
        report = evidence(safety='E' * 999)
        self.assertLessEqual(len(safety_profile_view({'safety_profile': report})['evidence']['safety']), 160)

    def test_no_drive_profile_blocks_even_with_good_evidence(self):
        report = dict(evidence(), profile='real_no_drive', drive_allowed_by_profile=False)
        self.assertEqual(new_goal_block({'safety_profile': report}), 'NEW_GOAL_PROFILE_NO_DRIVE:real_no_drive')

    def test_not_required_item_does_not_block(self):
        self.assertIsNone(new_goal_block({'safety_profile': evidence(sim_clock='EDGE_SIM_CLOCK_MISSING')}))


class ServerAdmission(web.Base):
    def set_evidence(self, **over):
        self.gate['safety_profile'] = evidence(**over)
        self.report()

    def view(self):
        return self.f.robot_view(self.f.robots['R'])['distributed']

    def test_bad_evidence_refuses_new_mission_but_keeps_continuation_flag(self):
        self.set_evidence(safety='EDGE_SAFETY_BLOCKED:STALL_PENDING')
        view = self.view()
        self.assertEqual(view['new_goal_block'], 'NEW_GOAL_EVIDENCE:safety:EDGE_SAFETY_BLOCKED:STALL_PENDING')
        self.assertTrue(view['motion_allowed'], 'RMF 어댑터의 연결 판정에 쓰는 값은 바꾸지 않는다')
        response = self.mission()
        self.assertEqual((response[0], self.code(response)), (409, 'safety_evidence_not_ready'))
        self.assertEqual(self.rows('missions'), [])
        check = self.f.distributed_goal_precheck('R', 'admin')
        self.assertFalse(check['ok'])
        self.assertIn(view['new_goal_block'], check['reasons'])

    def test_stop_requests_are_not_blocked(self):
        self.set_evidence(watchdog='EDGE_WATCHDOG_STATUS_STALE')
        for op in ('disarm', 'mapping_pause', 'mapping_stop'):
            self.assertEqual(self.op(op)[0], 202, op)

    def test_active_mission_is_not_invalidated_by_new_goal_block(self):
        self.set_evidence()
        mission_id, command_id = self.delivered_mission()
        self.ack(command_id, 'ACCEPTED'); self.ack(command_id, 'EXECUTING')
        self.set_evidence(safety='EDGE_SAFETY_BLOCKED:STALL_PENDING')
        self.report(); self.report()
        self.assertEqual(self.status_of(mission_id), 'EXECUTING')
        self.assertEqual(self.rows('commands', "type='cancel_mission'"), [])
        self.assertEqual(self.request('POST', f'/api/v1/missions/{mission_id}/cancel', body={})[0], 202)

    def test_evidence_turning_bad_before_delivery_is_left_to_the_gate(self):
        """접수 뒤·전달 전 증거 변화는 서버가 임무를 되돌리지 않는다. 게이트가 접수 때 최종 거부한다(문서화한 한계)."""
        self.set_evidence()
        status, view = self.mission()
        self.assertEqual(status, 201, view)
        self.set_evidence(safety='EDGE_SAFETY_BLOCKED:STALL_PENDING')
        self.assertIn(self.status_of(view['mission_id']), ('QUEUED', 'DISPATCHED'))

    def test_older_gate_without_profile_behaves_as_before(self):
        self.assertIsNone(self.view()['safety_profile'])
        self.assertIsNone(self.view()['new_goal_block'])
        self.assertEqual(self.mission()[0], 201)

    def test_evidence_of_offline_central_is_not_shown(self):
        self.set_evidence()
        self.central['connected'] = False
        self.report()
        self.assertIsNone(self.view()['safety_profile'])


class GateToServer(profile.ProfileChain):
    """게이트 판정 코드 → 실제 Agent 상태 조립 코드(snapshot) → 서버 화면 값."""

    def state(self):
        report = super().state()
        node = getattr(self, 'node', None)
        if node is not None and 'gate' in node.samples:
            now = time.monotonic()
            node.samples['central'] = (now, {'edge_session': ['edge-7', 1], 'edge_boot_id': '7', 'age_ms': {}})
            node.samples['edge'] = (now, {'link_connected': True, 'binder': {'edge_heartbeat_age_s': 0.1}, 'safety': {}})
            # 사슬 시험이 손으로 옮기던 게이트 요약을 Agent가 실제로 보내는 키 묶음으로 바꾼다.
            report['distributed']['central']['goal_gate'] = node.snapshot()['distributed']['central']['goal_gate']
        return report

    def test_real_gate_evidence_reaches_dashboard(self):
        self.assertEqual(self.operate('arm')[1]['status'], 'SUCCEEDED')
        shown = self.view()['safety_profile']
        self.assertEqual((shown['profile'], shown['evidence']['watchdog']), ('mock', 'OK'))
        self.assertIsNone(self.view()['new_goal_block'])
        self.evidence_over = {'safety': u.safety(state='STALL_PENDING', not_ready=[])}
        self.step(2)
        self.assertIsNotNone(self.g.arm)
        self.assertIn('STALL_PENDING', self.view()['new_goal_block'])
        self.assertEqual(self.code(self.mission()), 'safety_evidence_not_ready')


class MapLocation(saved.Saved):
    def test_location_follows_selection_not_robot(self):
        self.assertNotIn('location', self.view())
        self.select()
        view = self.view()
        self.assertEqual(view['state'], 'SELECTED_NOT_APPLIED')
        for key in ('facility', 'building', 'level_name'):
            self.assertTrue(view['location'][key], view['location'])
        self.assertNotIn('storage_key', str(view['location']))
        self.apply()
        self.assertEqual(self.view()['state'], 'READY')
        self.assertEqual(self.view()['location']['floor_id'], view['location']['floor_id'])
        self.select(action='clear')
        self.assertNotIn('location', self.view())


class GuideEvidence(guide.Guide):
    def test_destination_unavailable_and_no_mission_when_evidence_bad(self):
        self.open_service()
        self.gate['safety_profile'] = evidence(watchdog='EDGE_WATCHDOG_STATUS_STALE')
        self.report()
        status, body = self.ask()
        self.assertEqual((status, body['status'], body['reason']), (201, 'UNAVAILABLE', 'ROBOT_NOT_READY'), body)
        self.assertEqual(self.rows('missions'), [])
        self.gate['safety_profile'] = evidence()
        self.report(); self.report()
        self.assertEqual(self.rows('missions'), [], '증거가 돌아와도 이전 요청은 자동으로 출발하지 않는다')

    def test_disabled_guide_reason_text_names_the_gate(self):
        from fleet_server.guide import REASON_TEXT
        self.assertIn('Central 목표 검증', REASON_TEXT['CENTRAL_GOAL_GATE_UNAVAILABLE'])


if __name__ == '__main__':
    unittest.main()
