"""[D16 · B1] 운영 권한(Lease) 상실 시 주행 승인 폐기·정지 요청. 실제 서버 서비스·HTTP 처리기·SQLite + 모의 Agent·게이트 보고.

모의 보고는 게이트·LIMO 코드를 실행하지 않는다. PASS는 서버가 '무엇을 보내고 무엇을 막는가'의 근거이며 로봇 정지의 근거가 아니다.
"""
import time
import unittest
from unittest.mock import patch

import test_d5_web_contract as web
from fleet_server import authority
from fleet_server.auth import Principal

OPENING = ('arm', 'mapping_start', 'mapping_resume')


class Tools(web.Base):
    def setUp(self):
        super().setUp()
        self.gate.update(armed=False, arm_id=None, mapping='IDLE')
        self.report()
        self.delivered = []

    # ---- 도구 ----
    def tick(self, pause=0.01):
        time.sleep(pause)                      # ack 시각보다 뒤의 보고가 되게 한다
        commands = self.report()['commands']
        self.delivered += [c['payload']['op'] for c in commands if c['type'] == 'distributed_op']
        return commands

    def run_op(self, op, result='SUCCEEDED'):
        """관리자 요청 → 전달 → 모의 게이트 반영 → ACK → 새 보고."""
        status, view = self.op(op)
        self.assertEqual(status, 202, view)
        self.assertIn(view['command_id'], [c['command_id'] for c in self.tick()])
        if result == 'SUCCEEDED':
            self.gate.update({'arm': {'armed': True, 'arm_id': 'arm-1'}, 'disarm': {'armed': False, 'arm_id': None},
                              'mapping_start': {'mapping': 'RUNNING'}, 'mapping_pause': {'mapping': 'PAUSED'},
                              'mapping_stop': {'mapping': 'STOPPED'}}.get(op, {}))
        self.ack(view['command_id'], 'ACCEPTED')
        self.ack(view['command_id'], result)
        self.tick()
        return view['command_id']

    def mapping(self):
        self.run_op('arm')
        self.run_op('mapping_start')
        self.delivered.clear()

    def expire_lease(self):
        self.f.db.x('UPDATE locks SET expires_at=? WHERE robot_id=?', (time.time() - 1, 'R'))

    def revoking(self):
        record = self.f.drive_revocation('R')
        return record and record['reason']

    def apply_stops(self, commands, paused=True):
        """모의 게이트가 받은 정지 명령을 반영하고 ACK한다."""
        for c in commands:
            if c['type'] != 'distributed_op':
                continue
            op = c['payload']['op']
            self.assertNotIn(op, OPENING)
            if op == 'disarm':
                self.gate.update(armed=False, arm_id=None)
            if self.gate['mapping'] == 'RUNNING':
                self.gate['mapping'] = 'PAUSED' if paused else 'PAUSE_REQUESTED'
            self.ack(c['command_id'], 'ACCEPTED')
            self.ack(c['command_id'], 'SUCCEEDED')

    def event_kinds(self):
        return [e['kind'] for e in self.f.events(limit=200)]


class Authority(Tools):
    # ---- 상실 원인별 ----
    def test_lease_expiry_during_mapping_stops_and_confirms(self):
        self.mapping()
        self.expire_lease()
        commands = self.tick()
        self.assertEqual(sorted(c['payload']['op'] for c in commands), ['disarm', 'mapping_pause'])
        self.assertEqual(self.revoking(), 'LEASE_EXPIRED')
        self.apply_stops(commands)
        self.tick()
        self.assertIsNone(self.revoking())
        self.assertIsNone(self.f.drive_binding('R'))
        self.assertIn('drive_authority_revoke_confirmed', self.event_kinds())
        self.tick(); self.tick()
        self.assertFalse(set(self.delivered) & set(OPENING), self.delivered)          # 아무것도 다시 켜지 않는다

    def test_expiry_is_judged_without_any_agent_report(self):
        self.mapping()
        self.expire_lease()
        self.f.housekeeping()
        self.assertEqual(self.revoking(), 'LEASE_EXPIRED')
        self.assertEqual(len(self.rows('commands', "type='distributed_op' AND status='PENDING'")), 2)

    def test_release_and_force_release_queue_stop_at_once(self):
        for action in ('release', 'force_release'):
            with self.subTest(action):
                self.setUp()
                self.mapping()
                self.f.lease_action('R', web.baseline.ADMIN, action)
                self.assertEqual(self.revoking(), 'LEASE_RELEASED')
                self.assertEqual(sorted(c['payload']['op'] for c in self.tick()), ['disarm', 'mapping_pause'])

    def test_replaced_lease_cannot_reuse_the_old_approval(self):
        self.mapping()
        self.expire_lease()
        other = Principal('admin2', 'admin')
        lease = self.f.lease_action('R', other, 'acquire', 60)              # 만료를 주기 작업이 보기 전에 새 운영자가 획득
        self.assertEqual(self.revoking(), 'LEASE_REPLACED')
        for op in OPENING:
            with self.assertRaises(web.ApiError) as e:
                self.f.request_distributed_op('R', other, {'op': op, 'lease_epoch': lease['epoch']})
            self.assertEqual(e.exception.code, 'drive_authority_revoking', op)
        self.apply_stops(self.tick())
        self.tick()
        self.assertIsNone(self.revoking())
        with self.assertRaises(web.ApiError) as e:                          # 옛 arm은 없다: arm부터 다시
            self.f.request_distributed_op('R', other, {'op': 'mapping_resume', 'lease_epoch': lease['epoch']})
        self.assertEqual(e.exception.code, 'drive_blocked')
        self.assertEqual(self.f.request_distributed_op('R', other, {'op': 'arm', 'lease_epoch': lease['epoch']})['status'], 'PENDING')

    def test_undelivered_opening_command_is_never_delivered_after_loss(self):
        status, view = self.op('arm')
        self.assertEqual(status, 202)
        self.f.lease_action('R', web.baseline.ADMIN, 'release')
        self.tick(); self.tick()
        self.assertNotIn('arm', self.delivered)
        self.assertIn('disarm', self.delivered)

    def test_server_restart_agent_reconnect_and_central_restart_are_distinguished(self):
        for change, reason in (('server', 'SERVER_RESTARTED'), ('central', 'CENTRAL_SESSION_CHANGED'), ('agent', 'AGENT_RECONNECTED')):
            with self.subTest(change):
                self.setUp()
                self.mapping()
                if change == 'server':
                    self.f.boot_id = 'other-boot'
                    self.tick()
                elif change == 'central':
                    self.central['central_session'] = 'cs-2'
                    self.tick()
                else:
                    self.f.hello('R', dict(self.f.robots['R']['agent'], boot_id='a2'))
                self.assertEqual(self.revoking(), reason)

    def test_lost_communication_discards_approval_and_sends_stop_on_return(self):
        self.mapping()
        self.f.robots['R']['last_seen'] = time.time() - 60
        self.f.housekeeping()
        self.assertEqual(self.revoking(), 'ROBOT_COMMUNICATION_LOST')
        self.assertEqual(self.rows('commands', "type='distributed_op' AND status='PENDING'"), [])   # 끊긴 동안에는 보낼 수 없다
        self.f.robots['R']['reconciled'] = True                       # 모의: Agent 재동기화 완료
        self.assertIn('disarm', [c['payload']['op'] for c in self.tick()])

    def test_failed_disarm_is_resent_and_pending_blocks_everything(self):
        self.mapping()
        self.f.lease_action('R', web.baseline.ADMIN, 'release')
        commands = self.tick()
        for c in commands:
            self.ack(c['command_id'], 'ACCEPTED'); self.ack(c['command_id'], 'FAILED')
        with patch.object(authority, 'RESEND_MIN_S', 0.0):
            again = [c['payload']['op'] for c in self.tick()]
        self.assertIn('disarm', again)
        self.assertEqual(self.revoking(), 'LEASE_RELEASED')
        view = self.f.robot_view(self.f.robots['R'])['distributed']
        self.assertFalse(view['motion_allowed'])
        self.assertIn('DRIVE_AUTHORITY_REVOKE_PENDING', view['block_reasons'])
        self.assertEqual(view['operating_authority']['revoking']['reason'], 'LEASE_RELEASED')
        self.lease = self.f.lease_action('R', web.baseline.ADMIN, 'acquire', 60)     # 운영 권한 재획득은 된다
        self.assertIn(self.code(self.mission()), ('mapping_active', 'reconciliation_required'))     # 새 임무는 어느 사유든 거부
        self.assertEqual(self.f.unresolved_block('R'), 'DRIVE_AUTHORITY_REVOKE_PENDING')

    def test_pause_not_yet_evidenced_keeps_it_pending(self):
        self.mapping()
        self.expire_lease()
        self.apply_stops(self.tick(), paused=False)
        self.tick(); self.tick()
        self.assertEqual(self.revoking(), 'LEASE_EXPIRED')
        self.gate['mapping'] = 'PAUSED'
        self.tick()
        self.assertIsNone(self.revoking())

    def test_gate_report_older_than_the_disarm_result_is_not_confirmation(self):
        self.mapping()
        self.gate.update(armed=False, mapping='PAUSED')
        self.report()
        self.f.revoke_drive_authority('R', 'TEST')          # 여는 요청의 결과보다 새로운 보고가 있어 조용히 해제
        self.assertIsNone(self.revoking())
        self.setUp(); self.mapping()
        self.expire_lease()
        commands = self.tick()
        self.gate.update(armed=False, mapping='PAUSED')
        self.report()                                        # 아직 disarm 결과 없음
        self.assertEqual(self.revoking(), 'LEASE_EXPIRED')
        self.assertTrue(commands)

    def test_normal_end_after_operator_stop_sends_nothing(self):
        self.mapping()
        self.run_op('mapping_pause'); self.run_op('disarm')
        self.delivered.clear()
        self.f.lease_action('R', web.baseline.ADMIN, 'release')
        self.tick()
        self.assertIsNone(self.revoking())
        self.assertEqual(self.delivered, [])
        self.assertIn('drive_authority_released', self.event_kinds())

    def test_renewal_same_owner_and_viewer_reading_keep_authority(self):
        self.mapping()
        self.f.lease_action('R', web.baseline.ADMIN, 'renew', 60)
        self.f.lease_action('R', web.baseline.ADMIN, 'acquire', 60)
        self.assertEqual(self.request('GET', '/api/v1/robots', 'operator')[0], 200)
        self.tick(); self.f.housekeeping()
        self.assertIsNone(self.revoking())
        self.assertEqual(self.delivered, [])
        self.assertEqual(self.f.drive_authority_view('R')['holder'], {'owner': 'admin', 'lease_epoch': self.lease['epoch']})

    def test_moving_without_any_lease_or_record_is_stopped(self):
        self.f.lease_action('R', web.baseline.ADMIN, 'release')
        self.gate.update(armed=True, arm_id='outside', mapping='RUNNING')
        self.assertEqual(sorted(c['payload']['op'] for c in self.tick()), ['disarm', 'mapping_pause'])
        self.assertEqual(self.revoking(), 'NO_OPERATING_LEASE')

    def test_running_mission_is_canceled_with_the_approval(self):
        self.run_op('arm')
        mission_id, _ = self.delivered_mission()
        self.expire_lease()
        ops = [c['type'] for c in self.tick()]
        self.assertIn('cancel_mission', ops)
        self.assertIn('distributed_op', ops)
        self.assertIn(self.status_of(mission_id), ('CANCELING', 'RECONCILIATION_REQUIRED'))

    def test_server_only_sends_stop_direction_commands(self):
        self.mapping()
        self.expire_lease()
        for _ in range(5):
            with patch.object(authority, 'RESEND_MIN_S', 0.0):
                self.tick()
        server = [r for r in self.rows('commands', "type='distributed_op'") if 'server:authority' in r['payload_json']]
        self.assertTrue(server)
        self.assertFalse([r for r in server for op in OPENING if '"op": "%s"' % op in r['payload_json']])

    def test_single_configuration_is_untouched(self):
        self.f.cfg.central_goal_gate = False
        self.f.check_drive_authority('R')
        self.f.on_new_lease('R'); self.f.on_robot_unreachable('R'); self.f.on_agent_reconnected('R')
        self.assertIsNone(self.f.drive_revocation('R'))


class RmfDelegation(Tools):
    """사용자 결정 A: 관리자가 RMF에 지정한 Lease에 한해 그 관리자가 arm. 승인 이월 없음."""
    OTHER = Principal('admin2', 'admin')

    def assign(self, ttl=60):
        self.f.lease_action('R', web.baseline.ADMIN, 'release')
        self.tick()
        status, lease = self.request('POST', '/api/v1/robots/R/lock', 'admin', {'action': 'acquire', 'assign_rmf': True, 'ttl_s': ttl})
        self.assertEqual(status, 200, lease)
        self.lease = lease
        return lease

    def refused(self, op, who=web.baseline.ADMIN, epoch=None):
        with self.assertRaises(web.ApiError) as e:
            self.f.request_distributed_op('R', who, {'op': op, 'name': 'm', 'lease_epoch': self.lease['epoch'] if epoch is None else epoch})
        return e.exception.code

    def test_assigning_admin_may_arm_and_rmf_mission_is_admitted(self):
        lease = self.assign()
        self.assertEqual(self.f.drive_authority_view('R')['delegated'], {'owner': 'rmf-R', 'assigned_by': 'admin'})
        self.run_op('arm')
        self.assertEqual(self.f.drive_binding('R')['owner'], 'rmf-R')
        status, view = self.request('POST', '/api/v1/missions', 'rmf', self.mission_body('rmf:1', principal_lease=lease))
        self.assertEqual(status, 201, view)

    def test_unassigned_rmf_lease_and_other_admin_are_refused(self):
        self.f.lease_action('R', web.baseline.ADMIN, 'release')
        self.lease = self.f.lease_action('R', self.rmf, 'acquire', 60)       # 관리자 지정을 거치지 않은 RMF Lease(API로는 불가)
        self.assertIsNone(self.f.delegation('R'))
        self.assertEqual(self.refused('arm'), 'lease_required')
        self.assign()
        self.assertEqual(self.refused('arm', self.OTHER), 'lease_required')
        self.f.lease_action('R', self.OTHER, 'acquire', 60, assigned_owner='rmf-R')      # 다른 관리자의 갱신은 지정자를 바꾸지 않는다
        self.assertEqual(self.refused('arm', self.OTHER), 'lease_required')
        self.assertEqual(self.rows('commands', "type='distributed_op'"), [])

    def test_only_arm_is_delegated_and_epoch_must_match(self):
        self.assign()
        for op in ('mapping_start', 'mapping_resume', 'save', 'confirm_localization'):
            self.assertEqual(self.refused(op), 'lease_required', op)
        self.assertEqual(self.refused('arm', epoch=self.lease['epoch'] - 1), 'lease_required')

    def test_rmf_lease_loss_discards_the_approval_and_closes_arm(self):
        for how, reason in (('expire', 'LEASE_EXPIRED'), ('release', 'LEASE_RELEASED')):
            with self.subTest(how):
                self.setUp()
                self.assign(); self.run_op('arm')
                if how == 'expire':
                    self.expire_lease()
                else:
                    self.f.lease_action('R', web.baseline.ADMIN, 'force_release')
                commands = self.tick()
                self.assertEqual(self.revoking(), reason)
                self.assertEqual([c['payload']['op'] for c in commands if c['type'] == 'distributed_op'], ['disarm'])
                self.assertEqual(self.refused('arm'), 'lease_required')
                self.apply_stops(commands); self.tick()
                self.assertIsNone(self.revoking())
                self.assertEqual(self.refused('arm'), 'lease_required')            # 확인 뒤에도 지정 Lease가 없으면 불가

    def test_nothing_is_carried_over_from_the_admin_lease(self):
        self.run_op('arm')
        self.f.lease_action('R', web.baseline.ADMIN, 'release')
        status, lease = self.request('POST', '/api/v1/robots/R/lock', 'admin', {'action': 'acquire', 'assign_rmf': True, 'ttl_s': 60})
        self.lease = lease
        self.assertEqual(self.revoking(), 'LEASE_RELEASED')
        self.assertEqual(self.refused('arm'), 'drive_authority_revoking')
        self.assertEqual(self.code(self.request('POST', '/api/v1/missions', 'rmf', self.mission_body('rmf:c', principal_lease=lease))),
                         'reconciliation_required')                       # 폐기 중에는 RMF 임무도 받지 않는다
        self.apply_stops(self.tick()); self.tick()
        self.assertFalse(self.gate['armed'])
        self.run_op('arm')                                            # 새 승인은 관리자의 명시적 요청으로만

    def test_pending_delegated_arm_is_not_delivered_after_loss(self):
        self.assign()
        self.assertEqual(self.op('arm')[0], 202)
        self.expire_lease()
        self.delivered.clear()
        self.tick(); self.tick()
        self.assertNotIn('arm', self.delivered)


if __name__ == '__main__':
    unittest.main()
