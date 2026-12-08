"""취소·재전송·불확실(UNKNOWN)·게이트 재시작 계약 시험(소켓·ROS 없음). 게이트·Agent는 모의이므로 서버·어댑터 계약의 근거일 뿐이다."""
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import Mock

import test_d5_followup as follow
import test_d5_web_contract as web
import test_phase5_guide as baseline
from fleet_server import cancel_policy
from limo_rmf_adapter.mission_client import MissionApiUnavailable
from limo_rmf_adapter.runner import CANCEL_ATTEMPTS_MAX, MissionRunner

NOTHING = 'NOTHING_TO_CANCEL: no tracked goal for this mission'


class Cancel(web.Base):
    def cancels(self, mission_id):
        return self.rows('commands', f"type='cancel_mission' AND mission_id='{mission_id}'")

    def age_cancels(self, seconds):
        """취소 명령을 과거로 밀어 간격·만료 조건을 만든다(sleep 없이)."""
        self.f.db.x("UPDATE commands SET created_at=created_at-?, expires_at=expires_at-?, acked_at=acked_at-? WHERE type='cancel_mission'",
                    (seconds, seconds, seconds))

    def executing(self):
        mission_id, command_id = self.delivered_mission()
        self.ack(command_id, 'EXECUTING')
        return mission_id, command_id

    def track(self, mission_id, command_id):
        self.execution['active'] = {'mission_id': mission_id, 'command_id': command_id, 'goal_uuid': None, 'goal_handle_available': True}

    def uncertain(self):
        mission_id, command_id = self.executing()
        self.ack(command_id, 'RECONCILIATION_REQUIRED', 'central gate silent')
        self.report()
        return mission_id, command_id

    def deliver_cancel(self):
        found = [c for c in self.report()['commands'] if c['type'] == 'cancel_mission']
        self.assertEqual(len(found), 1, found)
        return found[0]['command_id']


class CancelIdempotency(Cancel):
    def test_repeated_requests_make_one_command(self):
        mission_id, _ = self.executing()
        for _ in range(10):
            self.f.cancel_mission(mission_id, 'admin', operator=True)
        self.assertEqual(len(self.cancels(mission_id)), 1)
        self.assertEqual(self.status_of(mission_id), 'CANCELING')
        self.assertEqual(self.f.mission(mission_id)['cancel']['state'], 'PENDING')

    def test_same_request_id_never_creates_a_second_command(self):
        mission_id, _ = self.executing()
        self.f.cancel_mission(mission_id, 'rmf-R', request_id='r1')
        self.ack(self.deliver_cancel(), 'REJECTED', NOTHING)
        self.age_cancels(60)
        self.f.cancel_mission(mission_id, 'rmf-R', request_id='r1')
        self.assertEqual(len(self.cancels(mission_id)), 1)

    def test_bad_request_id_is_refused(self):
        mission_id, _ = self.executing()
        for bad in ('', 'x' * 129, 5, ['a']):
            response = self.request('POST', f'/api/v1/missions/{mission_id}/cancel', body={'request_id': bad})
            self.assertEqual(self.code(response), 'bad_request_id', bad)
        self.assertEqual(self.cancels(mission_id), [])

    def test_uncertain_mission_stays_uncertain_and_recoverable(self):
        mission_id, command_id = self.uncertain()
        self.assertEqual(self.request('POST', f'/api/v1/missions/{mission_id}/cancel', body={})[0], 202)
        self.assertEqual(self.status_of(mission_id), 'RECONCILIATION_REQUIRED')   # CANCELING에 갇히지 않는다
        self.ack(self.deliver_cancel(), 'ACCEPTED')
        self.assertEqual(self.status_of(mission_id), 'RECONCILIATION_REQUIRED')

    def test_automatic_requester_is_bounded_but_operator_is_not(self):
        mission_id, _ = self.uncertain()
        for n in range(8):
            self.f.cancel_mission(mission_id, 'rmf-R', request_id=f'r{n}')
            self.age_cancels(600)                          # 전달되지 못한 채 만료
            self.f.housekeeping()
        self.assertEqual(len(self.cancels(mission_id)), cancel_policy.CANCEL_AUTO_MAX)
        self.f.cancel_mission(mission_id, 'admin', operator=True)
        self.assertEqual(len(self.cancels(mission_id)), cancel_policy.CANCEL_AUTO_MAX + 1)
        self.assertEqual(self.status_of(mission_id), 'RECONCILIATION_REQUIRED')

    def test_nothing_to_cancel_stops_automatic_retry_unless_goal_is_tracked(self):
        mission_id, command_id = self.uncertain()
        self.f.cancel_mission(mission_id, 'rmf-R', request_id='r1')
        self.ack(self.deliver_cancel(), 'REJECTED', NOTHING)
        self.age_cancels(60)
        self.f.cancel_mission(mission_id, 'rmf-R', request_id='r2')
        self.assertEqual(len(self.cancels(mission_id)), 1)
        self.assertFalse(self.f.mission(mission_id)['cancel']['auto_retry_allowed'])
        self.track(mission_id, command_id); self.report()          # 로봇이 아직 추적 중이라고 보고하면 정지 요청을 다시 허용
        self.assertTrue(self.f.mission(mission_id)['cancel']['auto_retry_allowed'])
        self.f.cancel_mission(mission_id, 'rmf-R', request_id='r3')
        self.assertEqual(len(self.cancels(mission_id)), 2)

    def test_minimum_interval_applies_to_operator_too(self):
        mission_id, _ = self.uncertain()
        self.f.cancel_mission(mission_id, 'admin', operator=True)
        self.ack(self.deliver_cancel(), 'REJECTED', NOTHING)
        self.f.cancel_mission(mission_id, 'admin', operator=True)
        self.assertEqual(len(self.cancels(mission_id)), 1)
        self.age_cancels(cancel_policy.CANCEL_RETRY_MIN_S + 0.1)
        self.f.cancel_mission(mission_id, 'admin', operator=True)
        self.assertEqual(len(self.cancels(mission_id)), 2)


class ManualRetry(Cancel):
    """접수만 되고 결과가 없는 취소: 목표가 추적 중이면 관리자의 새 요청은 간격 뒤에 새 명령을 만든다. 자동 호출자는 만들지 않는다."""

    def stuck(self):
        mission_id, command_id = self.executing()
        self.track(mission_id, command_id); self.report()
        self.f.cancel_mission(mission_id, 'admin', request_id='click-1', operator=True)
        cancel = self.deliver_cancel()
        self.ack(cancel, 'ACCEPTED', 'cancel requested at Central gate')
        return mission_id, command_id

    def later(self, seconds=cancel_policy.CANCEL_RETRY_MIN_S + 0.1):
        self.f.db.x("UPDATE commands SET created_at=created_at-? WHERE type='cancel_mission'", (seconds,))
        self.report()

    def admin_cancel(self, mission_id, request_id):
        response = self.request('POST', f'/api/v1/missions/{mission_id}/cancel', body={'request_id': request_id})
        self.assertEqual(response[0], 202, response)
        return response[1]

    def test_interval_then_new_request_makes_exactly_one_more(self):
        mission_id, _ = self.stuck()
        self.admin_cancel(mission_id, 'click-2')
        self.assertEqual(len(self.cancels(mission_id)), 1)                    # 간격 안
        self.later()
        self.assertTrue(self.f.mission(mission_id)['cancel']['manual_retry_allowed'])
        self.admin_cancel(mission_id, 'click-3')
        self.admin_cancel(mission_id, 'click-4')
        self.assertEqual(len(self.cancels(mission_id)), 2)
        self.deliver_cancel()                                                  # 새 명령 ID로 Agent에 전달된다
        self.assertEqual(self.status_of(mission_id), 'CANCELING')

    def test_same_logical_request_never_adds_a_command(self):
        mission_id, _ = self.stuck()
        self.later()
        for _ in range(3):
            self.admin_cancel(mission_id, 'click-1')
        self.assertEqual(len(self.cancels(mission_id)), 1)
        self.admin_cancel(mission_id, 'click-2'); self.later(); self.admin_cancel(mission_id, 'click-2')
        self.assertEqual(len(self.cancels(mission_id)), 2)

    def test_automatic_callers_do_not_use_the_manual_window(self):
        mission_id, _ = self.stuck()
        for n in range(6):
            self.later()
            self.f.cancel_mission(mission_id, 'rmf-R', request_id=f'rmf-{n}')
            self.f.cancel_mission(mission_id, 'lease-lost')
            self.f.cancel_mission(mission_id, 'visitor:vl')
        self.assertEqual(len(self.cancels(mission_id)), 1)
        self.assertFalse(self.f.mission(mission_id)['cancel']['auto_retry_allowed'])

    def test_unaccepted_command_is_resent_instead_of_duplicated(self):
        mission_id, command_id = self.executing()
        self.track(mission_id, command_id); self.report()
        self.f.cancel_mission(mission_id, 'admin', operator=True)
        cancel = self.deliver_cancel()                                         # SENT, 접수 ACK 없음
        self.later()
        self.f.cancel_mission(mission_id, 'admin', operator=True)
        self.assertEqual(len(self.cancels(mission_id)), 1)
        self.f.db.x("UPDATE commands SET sent_at=sent_at-? WHERE command_id=?", (self.f.cfg.resend_after_s + 1, cancel))
        self.assertEqual(self.deliver_cancel(), cancel)

    def test_not_tracked_or_other_goal_closes_the_window(self):
        mission_id, command_id = self.stuck()
        for active in (None, {'mission_id': 'm_other', 'command_id': command_id, 'goal_handle_available': True},
                       {'mission_id': mission_id, 'command_id': 'c_other', 'goal_handle_available': True}):
            with self.subTest(active=active):
                self.execution['active'] = active; self.later()
                self.admin_cancel(mission_id, f'again-{active and active["command_id"]}-{active and active["mission_id"]}')
                self.assertEqual(len(self.cancels(mission_id)), 1)

    def test_previous_gate_session_closes_the_window(self):
        mission_id, _ = self.stuck()
        self.central['central_session'] = 'cs-new'; self.gate.update(armed=False, arm_id=None); self.later()
        self.assertFalse(self.f.mission(mission_id)['cancel']['manual_retry_allowed'])
        self.admin_cancel(mission_id, 'after-restart')
        self.assertEqual(len(self.cancels(mission_id)), 1)
        self.assertEqual(self.status_of(mission_id), 'RECONCILIATION_REQUIRED')

    def test_finished_mission_gets_no_cancel_and_new_mission_is_untouched(self):
        mission_id, command_id = self.stuck()
        self.ack(command_id, 'CANCELED'); self.execution['active'] = None; self.report()
        self.later(); self.admin_cancel(mission_id, 'late')
        self.assertEqual(len(self.cancels(mission_id)), 1)
        second = self.mission(key='k2')[1]['mission_id']
        self.admin_cancel(mission_id, 'late-2')
        self.assertEqual(self.cancels(second), [])

    def test_retry_never_closes_the_mission_and_blocks_new_motion(self):
        mission_id, _ = self.stuck()
        for n in range(4):
            self.later(); self.admin_cancel(mission_id, f'r{n}')
        self.assertEqual(self.status_of(mission_id), 'CANCELING')
        self.assertEqual(self.code(self.mission(key='k2')), 'robot_busy')

    def test_uncertain_mission_retry_keeps_unknown(self):
        mission_id, command_id = self.stuck()
        self.ack(command_id, 'RECONCILIATION_REQUIRED', 'x'); self.later()
        self.admin_cancel(mission_id, 'unknown-retry')
        self.assertEqual(len(self.cancels(mission_id)), 2)
        self.assertEqual(self.status_of(mission_id), 'RECONCILIATION_REQUIRED')
        self.assertIn(self.code(self.mission(key='k2')), ('robot_busy', 'reconciliation_required'))

    def test_disarm_is_not_limited_while_cancel_is_pending(self):
        mission_id, _ = self.stuck()
        for _ in range(5):
            self.assertEqual(self.op('disarm')[0], 202)
        self.assertEqual(len(self.rows('commands', "type='distributed_op'")), 5)
        self.assertEqual(len([c for c in self.report()['commands'] if c['type'] == 'distributed_op']), 5)

    def test_only_admin_reaches_the_manual_path(self):
        mission_id, _ = self.stuck()
        self.later()
        for who in ('operator', 'nobody'):
            self.assertIn(self.request('POST', f'/api/v1/missions/{mission_id}/cancel', who, {'request_id': who})[0], (401, 403), who)
        self.assertEqual(len(self.cancels(mission_id)), 1)


class CancelEvidence(Cancel):
    def test_accepted_without_result_becomes_unknown_never_canceled(self):
        mission_id, _ = self.executing()
        self.f.cancel_mission(mission_id, 'admin', operator=True)
        self.ack(self.deliver_cancel(), 'ACCEPTED', 'cancel requested at Central gate')
        self.f.housekeeping()
        self.assertEqual(self.status_of(mission_id), 'CANCELING')                 # 여유 시간 안에는 기다린다
        self.age_cancels(600)
        self.f.housekeeping()
        self.assertEqual(self.status_of(mission_id), 'RECONCILIATION_REQUIRED')
        self.assertEqual(self.f.mission(mission_id)['cancel']['state'], 'UNCONFIRMED')

    def test_terminal_goal_ack_is_what_confirms_cancel(self):
        mission_id, command_id = self.executing()
        self.f.cancel_mission(mission_id, 'admin', operator=True)
        cancel = self.deliver_cancel()
        self.ack(command_id, 'CANCELED', 'CANCELED:USER_CANCEL')
        self.ack(cancel, 'SUCCEEDED')
        view = self.f.mission(mission_id)
        self.assertEqual((view['status'], view['cancel']['state']), ('CANCELED', 'CONFIRMED'))

    def test_goal_that_succeeded_is_not_reported_canceled(self):
        mission_id, command_id = self.executing()
        self.f.cancel_mission(mission_id, 'admin', operator=True)
        self.deliver_cancel()
        self.ack(command_id, 'SUCCEEDED')
        view = self.f.mission(mission_id)
        self.assertEqual((view['status'], view['cancel']['state']), ('SUCCEEDED', 'NOT_CANCELED'))


class StopWhileBlocked(Cancel):
    """로봇이 정리 필요 상태여도 정지 방향 요청은 도착한다. 이동 요청은 도착하지 않는다."""

    def block(self):
        mission_id, command_id = self.uncertain()
        self.f.robots['R']['reconciliation_required'] = True
        return mission_id, command_id

    def test_cancel_and_stop_ops_are_delivered(self):
        mission_id, _ = self.block()
        self.f.cancel_mission(mission_id, 'admin', operator=True)
        for op in ('disarm', 'mapping_pause', 'mapping_stop'):
            self.assertEqual(self.op(op)[0], 202, op)
        reply = self.report()
        self.assertTrue(reply['reconciliation_required'])
        kinds = sorted((c['type'], c['payload'].get('op')) for c in reply['commands'])
        self.assertEqual(kinds, [('cancel_mission', None), ('distributed_op', 'disarm'), ('distributed_op', 'mapping_pause'),
                                 ('distributed_op', 'mapping_stop')])

    def test_motion_opening_requests_are_refused_while_unknown(self):
        self.block()
        for op in ('arm', 'mapping_start', 'mapping_resume'):
            self.assertEqual(self.code(self.op(op)), 'reconciliation_required', op)
        self.assertIn(self.code(self.mission(key='k2')), ('robot_busy', 'reconciliation_required'))

    def test_flag_without_unfinished_mission_still_blocks_new_mission(self):
        self.f.robots['R']['reconciliation_required'] = True
        self.assertEqual(self.code(self.mission()), 'reconciliation_required')
        self.assertEqual(self.rows('missions'), [])
        self.assertFalse(self.f.robot_view(self.f.robots['R'])['distributed']['motion_allowed'])

    def test_queued_motion_command_is_not_delivered_while_blocked(self):
        status, view = self.mission()
        self.assertEqual(status, 201)
        self.f.robots['R']['reconciliation_required'] = True
        self.assertFalse([c for c in self.report()['commands'] if c['type'] == 'navigate_to_pose'])

    def test_not_reconciled_delivers_nothing(self):
        mission_id, _ = self.block()
        self.f.cancel_mission(mission_id, 'admin', operator=True)
        self.f.robots['R']['reconciled'] = False
        self.assertEqual(self.report()['commands'], [])


OPENING = ('arm', 'mapping_start', 'mapping_resume')


class ResendRevalidation(Cancel):
    def resend_now(self):
        self.f.db.x("UPDATE commands SET sent_at=sent_at-? WHERE status='SENT'", (self.f.cfg.resend_after_s + 1,))
        return self.report()['commands']

    def test_unchanged_conditions_resend_the_same_command(self):
        mission_id, command_id = self.delivered_mission()
        self.assertEqual([c['command_id'] for c in self.resend_now()], [command_id])
        self.assertEqual(self.status_of(mission_id), 'DISPATCHED')

    def test_changed_conditions_stop_the_resend_and_mark_unknown(self):
        changes = {'disarm': lambda: self.gate.update(armed=False), 'new_arm': lambda: self.gate.update(arm_id='arm-2'),
                   'map': lambda: self.central.update(map_version='v2'), 'edge_epoch': lambda: self.edge.update(epoch=4),
                   'mapping': lambda: self.gate.update(mapping='PAUSED'), 'edge_offline': lambda: self.edge.update(connected=False),
                   'lease': lambda: self.f.db.x("UPDATE locks SET expires_at=?", (time.time() - 1,)),
                   'blocked': lambda: self.gate.update(block_reasons=['EDGE_CLOCK_SYNC:x'])}
        for name, change in changes.items():
            with self.subTest(change=name):
                self.setUp()
                mission_id, _ = self.delivered_mission()
                change()
                commands = self.resend_now()
                self.assertFalse([c for c in commands if c['type'] == 'navigate_to_pose'], name)
                self.assertIn(self.status_of(mission_id), ('RECONCILIATION_REQUIRED', 'CANCELING'))
                self.assertFalse([c for c in self.resend_now() if c['type'] == 'navigate_to_pose'], name)

    def test_cancel_requested_goal_is_never_resent(self):
        mission_id, _ = self.delivered_mission()
        self.f.cancel_mission(mission_id, 'admin', operator=True)
        self.assertEqual([c['type'] for c in self.resend_now()], ['cancel_mission'])

    def test_arm_is_not_delivered_after_lease_or_session_change(self):
        for name, change in (('lease', lambda: self.f.db.x("UPDATE locks SET expires_at=?", (time.time() - 1,))),
                             ('session', lambda: self.central.update(central_session='cs-2'))):
            with self.subTest(change=name):
                self.setUp()
                self.assertEqual(self.op('arm')[0], 202)
                change()
                # [D16 · B1] 권한을 잃으면 서버가 정지 명령(disarm)은 보낸다. 여는 명령이 전달되지 않는 것은 그대로다.
                self.assertFalse([c for c in self.report()['commands'] if c['type'] == 'distributed_op' and c['payload']['op'] in OPENING])
                row = self.rows('commands', "type='distributed_op'")[0]
                self.assertEqual(row['status'], 'REJECTED')

    def test_sent_arm_is_not_resent_after_disarm_condition(self):
        self.assertEqual(self.op('arm')[0], 202)
        self.assertEqual(len([c for c in self.report()['commands'] if c['type'] == 'distributed_op']), 1)
        self.f.db.x("UPDATE locks SET expires_at=?", (time.time() - 1,))
        self.assertFalse([c for c in self.resend_now() if c['type'] == 'distributed_op' and c['payload']['op'] in OPENING])


class GateRestart(Cancel):
    def restart_gate(self):
        self.central['central_session'] = 'cs-restarted'
        self.gate.update(armed=False, arm_id=None)
        self.report()

    def test_new_session_marks_running_mission_unknown_without_agent_help(self):
        mission_id, _ = self.executing()
        self.restart_gate()
        view = self.f.mission(mission_id)
        self.assertEqual(view['status'], 'RECONCILIATION_REQUIRED')
        self.assertTrue(view['central_session_changed'])
        self.assertEqual(self.code(self.mission(key='k2')), 'lease_required')      # [D17] 게이트 재시작 전의 Lease는 해제된다
        self.gate.update(armed=True, arm_id='arm-2'); self.report()
        self.assertEqual(self.code(self.mission(key='k2')), 'lease_required')      # 새 arm 보고가 와도 옛 Lease는 돌아오지 않는다

    def test_lost_evidence_keeps_unknown_through_cancel_and_time(self):
        mission_id, _ = self.executing()
        self.restart_gate()
        self.f.cancel_mission(mission_id, 'admin', operator=True)
        self.ack(self.deliver_cancel(), 'REJECTED', NOTHING)
        self.age_cancels(6000); self.f.housekeeping(); self.report()
        self.assertEqual(self.status_of(mission_id), 'RECONCILIATION_REQUIRED')
        response = self.request('POST', f'/api/v1/missions/{mission_id}/recover', body={'note': 'robot is stationary, gate restarted'})
        self.assertEqual(self.code(response), 'terminal_evidence_missing')

    def test_offline_central_report_does_not_count_as_restart(self):
        mission_id, _ = self.executing()
        self.central['connected'] = False; self.report()
        self.assertEqual(self.status_of(mission_id), 'EXECUTING')


class LateTerminalAfterUnknown(Cancel):
    """불확실로 적은 뒤 종료 ACK가 오면 로봇 차단은 남고, 게이트 증거가 있는 운영자 복구로만 풀린다."""

    def scenario(self):
        mission_id, command_id = self.executing()
        self.ack(command_id, 'RECONCILIATION_REQUIRED', 'x')
        self.f.robots['R']['reconciliation_required'] = True
        self.ack(command_id, 'CANCELED', 'CANCELED:USER_CANCEL')
        self.report()
        self.assertEqual(self.status_of(mission_id), 'CANCELED')
        self.assertEqual(self.code(self.mission(key='k2')), 'reconciliation_required')
        return mission_id, command_id

    def unblock(self):
        return self.request('POST', '/api/v1/robots/R/recover', body={'note': 'robot is stationary, goal canceled'})

    def test_block_needs_gate_evidence(self):
        mission_id, command_id = self.scenario()
        self.assertEqual(self.code(self.unblock()), 'terminal_evidence_missing')
        wrong = {'command_id': command_id, 'mission_id': mission_id, 'terminal_status': 'SUCCEEDED', 'terminal_source': 'central_gate_result'}
        self.execution['journal_terminals'] = [wrong]; self.report()
        self.assertEqual(self.code(self.unblock()), 'terminal_evidence_missing')
        self.execution['journal_terminals'] = [dict(wrong, terminal_status='CANCELED')]; self.report()
        self.assertEqual(self.unblock()[0], 200)
        self.assertEqual(self.mission(key='k2')[0], 201)


class RunnerCancel(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(); self.addCleanup(tmp.cleanup)
        self.state = str(Path(tmp.name) / 'r.json')
        self.client = Mock()
        self.view = {'mission_id': 'm_old', 'status': 'RECONCILIATION_REQUIRED', 'cancel': {'auto_retry_allowed': False}}
        self.client.get_mission.side_effect = lambda mid: dict(self.view)
        self.client.cancel_mission.side_effect = lambda *a: dict(self.view)

    def runner(self):
        runner = MissionRunner(self.client, 'R', self.state, log=lambda m: None, poll_s=0.0)
        runner.orphans.add('m_old')
        return runner

    def ids(self):
        return [c.args[1] for c in self.client.cancel_mission.call_args_list]

    def test_one_request_while_server_does_not_allow_retry(self):
        runner = self.runner()
        for _ in range(30):
            runner._cancel_orphans()
        self.assertEqual(self.ids(), ['rmf-cancel:R:m_old:1'])

    def test_retries_are_bounded_even_if_always_allowed(self):
        self.view['cancel'] = {'auto_retry_allowed': True}
        runner = self.runner()
        for _ in range(30):
            runner._cancel_orphans()
        self.assertEqual(self.ids(), [f'rmf-cancel:R:m_old:{n}' for n in range(1, CANCEL_ATTEMPTS_MAX + 1)])

    def test_restart_does_not_resend_an_accepted_request(self):
        runner = self.runner()
        runner._cancel_orphans(); runner._save_state()
        again = self.runner()
        for _ in range(5):
            again._cancel_orphans()
        self.assertEqual(len(self.ids()), 1)

    def test_unreachable_server_keeps_same_id_with_backoff(self):
        self.client.cancel_mission.side_effect = MissionApiUnavailable('x')
        runner = MissionRunner(self.client, 'R', self.state, log=lambda m: None, poll_s=0.5)
        runner.orphans.add('m_old')
        for _ in range(20):
            runner._cancel_orphans()
        self.assertEqual(self.ids(), ['rmf-cancel:R:m_old:1'])              # 간격이 지나기 전에는 다시 보내지 않는다
        runner.cancel_next['m_old'] = 0.0
        runner._cancel_orphans()
        self.assertEqual(self.ids(), ['rmf-cancel:R:m_old:1'] * 2)

    def test_stop_on_uncertain_active_mission_sends_one_cancel(self):
        runner = MissionRunner(self.client, 'R', self.state, log=lambda m: None, poll_s=0.0)
        runner.active = {'mission_id': 'm_old', 'gen': runner.gen, 'idx': 0, 'status': 'RECONCILIATION_REQUIRED', 'cancel_sent': False}
        runner.stop()
        for _ in range(20):
            runner._maybe_cancel()
        self.assertEqual(len(self.ids()), 1)
        self.assertEqual(runner.active['status'], 'RECONCILIATION_REQUIRED')


if __name__ == '__main__':
    unittest.main()
