"""[D17] Lease를 획득 시점의 시스템 세대에 결속(재시작·시계 복구 전의 권한 무효화). 실제 서버·HTTP 처리기 + 모의 보고.

게이트·central_net의 대조(틈 0의 마지막 지점)는 실행하지 않는다. 여기서는 서버가 무엇을 해제·차단하고 arm에 무엇을 싣는지,
Agent가 무엇을 전달하는지만 확인한다.
"""
import copy
import unittest

import test_d5_proposal_merged  # noqa: F401  (rclpy 껍데기와 Agent 모듈 경로)
import test_d16_authority as b1
import test_d5_web_contract as web
from fleet_server.auth import Principal
from limo_robot_agent import distributed_adapter as da

ADMIN = web.baseline.ADMIN


class Generation(b1.Tools):
    """시계 복구가 켜진 실행."""
    CLOCK = {'enabled': True, 'session': 'clk-aaaa', 'attempts': 0, 'state': 'IDLE'}

    def setUp(self):
        super().setUp()
        self.central['clock_authority'] = copy.deepcopy(self.CLOCK)
        self.gate['clock_authority_api'] = 1                    # 도장을 대조하는 게이트의 모사
        self.report()
        self.f.lease_action('R', ADMIN, 'release')
        self.report()
        self.lease = self.f.lease_action('R', ADMIN, 'acquire', 120)

    # ---- 도구 ----
    def clock(self, **change):
        self.central['clock_authority'] = dict(self.central['clock_authority'], **change)   # 서버가 저장한 앞 보고를 바꾸지 않는다

    def acquire(self):
        self.lease = self.f.lease_action('R', ADMIN, 'acquire', 120)
        return self.lease

    def arm_payload(self):
        import json
        status, view = self.op('arm')
        self.assertEqual(status, 202, view)
        return json.loads(self.rows('commands', "command_id='%s'" % view['command_id'])[0]['payload_json'])

    def reasons(self):
        return [e['message'] for e in self.f.events(limit=200) if e['kind'] == 'lease_released' and 'generation' in e['message']]

    def settle(self):
        for _ in range(3):
            self.apply_stops(self.tick())

    # ---- 시험 ----
    def test_arm_carries_the_generation_seen_when_the_lease_was_acquired(self):
        payload = self.arm_payload()
        self.assertEqual(payload['authority'], {'clock_session': 'clk-aaaa', 'attempts': 0, 'server_boot': self.f.boot_id,
                                                'lease_epoch': self.lease['epoch']})

    def test_arm_sent_before_the_server_sees_a_recovery_still_carries_the_old_generation(self):
        """틈 0의 근거: 서버가 복구를 아직 모를 때 보낸 arm에는 옛 값이 실린다 → 게이트·central_net이 거부할 수 있다."""
        self.clock(attempts=1, session='clk-bbbb')            # Central에서는 일어났지만 아직 보고 전
        payload = self.arm_payload()
        self.assertEqual((payload['authority']['attempts'], payload['authority']['clock_session']), (0, 'clk-aaaa'))
        commands = self.tick()                                 # 이제 서버가 본다: 전달하지 않고 해제
        self.assertNotIn('arm', [c['payload']['op'] for c in commands if c['type'] == 'distributed_op'])
        self.assertIsNone(self.f.lease_view('R'))

    def test_recovery_releases_the_lease_and_discards_the_approval_once(self):
        self.mapping()
        self.clock(attempts=1)
        commands = self.tick()
        self.assertIsNone(self.f.lease_view('R'))
        self.assertEqual(self.revoking(), 'CLOCK_RECOVERY')
        self.assertTrue(set(c['payload']['op'] for c in commands) <= {'disarm', 'mapping_pause'})
        with self.assertRaises(web.ApiError) as e:
            self.f.request_distributed_op('R', ADMIN, {'op': 'arm', 'lease_epoch': self.lease['epoch']})
        self.assertEqual(e.exception.code, 'lease_required')
        self.apply_stops(commands); self.tick()
        self.assertIsNone(self.revoking())
        self.acquire(); self.tick(); self.tick()
        self.assertIsNotNone(self.f.lease_view('R'))           # 같은 값의 반복 보고는 새 Lease를 해제하지 않는다
        self.assertEqual(len([r for r in self.reasons() if 'CLOCK_RECOVERY' in r]), 1)
        self.assertEqual(self.arm_payload()['authority']['attempts'], 1)

    def test_every_generation_component_releases_the_old_lease(self):
        cases = {'CLOCK_RECOVERY': lambda: self.clock(attempts=5),                       # 중간 값을 놓쳐도
                 'CLOCK_SESSION_CHANGED': lambda: self.clock(session='clk-zzzz'),
                 'CENTRAL_SESSION_CHANGED': lambda: self.central.update(central_session='cs-9'),
                 'EDGE_RESTARTED': lambda: self.edge.update(boot_id='eb-9'),
                 'SERVER_RESTARTED': lambda: setattr(self.f, 'boot_id', 'boot-9'),
                 'AGENT_RESTARTED': lambda: self.f.robots['R']['agent'].update(boot_id='a9')}
        for reason, change in cases.items():
            with self.subTest(reason):
                self.setUp()
                change()
                if reason == 'AGENT_RESTARTED':
                    self.f.check_drive_authority('R')
                else:
                    self.report()
                self.assertIsNone(self.f.lease_view('R'))
                self.assertIn(reason, self.reasons()[0])

    def test_sensor_epoch_or_fault_changes_do_not_release_the_lease(self):
        self.edge.update(epoch=9)
        self.report(); self.report()
        self.assertIsNotNone(self.f.lease_view('R'))
        self.assertIsNone(self.f.generation_block('R'))

    def test_renewal_never_restamps_an_old_lease(self):
        self.clock(attempts=1)
        self.f.lease_action('R', ADMIN, 'renew', 120)          # 서버가 보기 전의 갱신
        self.f.lease_action('R', ADMIN, 'acquire', 120)        # 같은 소유자의 재획득도 갱신이다
        self.assertEqual(self.arm_payload()['authority']['attempts'], 0)
        self.report()
        self.assertIsNone(self.f.lease_view('R'))
        with self.assertRaises(web.ApiError):
            self.f.lease_action('R', ADMIN, 'renew', 120)

    def test_no_new_lease_while_recovery_is_in_progress(self):
        self.clock(attempts=1, state='CLOSING')
        self.report()
        with self.assertRaises(web.ApiError) as e:
            self.acquire()
        self.assertEqual(e.exception.code, 'clock_recovery_in_progress')
        self.clock(state='IDLE', session='clk-bbbb')
        self.report()
        self.acquire()
        self.assertEqual(self.arm_payload()['authority']['clock_session'], 'clk-bbbb')

    def test_recovery_failing_again_releases_the_newer_lease_too(self):
        for attempt in (1, 2, 3):
            self.clock(attempts=attempt, state='IDLE')
            self.report()
            self.assertIsNone(self.f.lease_view('R'), attempt)
            self.settle()
            self.acquire(); self.report()
            self.assertIsNotNone(self.f.lease_view('R'), attempt)

    def test_unknown_clock_state_blocks_without_releasing(self):
        for change in (lambda: self.central.pop('clock_authority'), lambda: self.clock(session=None),
                       lambda: self.clock(attempts=None), lambda: self.clock(state='WAIT_OK'),
                       lambda: self.central.update(clock_authority={'enabled': 'yes'})):
            self.setUp()
            change(); self.report()
            self.assertIsNotNone(self.f.lease_view('R'))
            self.assertTrue(self.f.generation_block('R').startswith('CLOCK_RECOVERY_'), self.f.generation_block('R'))
            status, body = self.op('arm')
            self.assertEqual(status, 409, body)
            self.assertEqual(self.rows('commands', "type='distributed_op' AND payload_json LIKE '%\"arm\"%'"), [])

    def test_lease_taken_without_a_current_report_cannot_open_in_a_clock_run(self):
        self.f.lease_action('R', ADMIN, 'release'); self.report()
        self.edge.update(connected=False); self.report()
        self.acquire()
        self.edge.update(connected=True); self.report()
        status, body = self.op('arm')
        self.assertEqual((status, self.code((status, body))), (409, 'lease_generation_unknown'), body)
        self.f.lease_action('R', ADMIN, 'release'); self.report()
        self.acquire()
        self.assertEqual(self.op('arm')[0], 202)

    def test_gate_without_authority_check_cannot_be_armed_in_a_clock_run(self):
        for value in (None, 0, '1', True):
            with self.subTest(value=value):
                self.setUp()
                if value is None:
                    del self.gate['clock_authority_api']
                else:
                    self.gate['clock_authority_api'] = value
                self.report()
                status, body = self.op('arm')
                self.assertEqual((status, self.code((status, body))), (409, 'gate_clock_authority_unavailable'), body)
                self.assertIsNotNone(self.f.lease_view('R'))

    def test_arm_is_not_delivered_if_gate_stops_reporting_the_check(self):
        self.assertEqual(self.op('arm')[0], 202)
        del self.gate['clock_authority_api']
        self.delivered.clear()
        self.tick()
        self.assertNotIn('arm', self.delivered)

    def test_rmf_delegation_and_missions_do_not_survive_recovery(self):
        self.f.lease_action('R', ADMIN, 'release'); self.report()
        status, lease = self.request('POST', '/api/v1/robots/R/lock', 'admin', {'action': 'acquire', 'assign_rmf': True, 'ttl_s': 60})
        self.lease = lease
        self.run_op('arm')
        status, view = self.request('POST', '/api/v1/missions', 'rmf', self.mission_body('rmf:1', principal_lease=lease))
        self.assertEqual(status, 201, view)
        self.report()
        self.clock(attempts=1)
        self.tick()
        self.assertIsNone(self.f.lease_view('R'))
        self.assertIsNone(self.f.delegation('R'))
        self.assertNotEqual(self.status_of(view['mission_id']), 'SUCCEEDED')
        self.assertIn(self.status_of(view['mission_id']), ('CANCELED', 'CANCELING', 'RECONCILIATION_REQUIRED', 'EXPIRED', 'REJECTED', 'FAILED'))


class NoClockRun(b1.Tools):
    """시계 복구가 없는 실행(Gazebo·일부 가상망·미적용): 기존 흐름을 바꾸지 않는다."""

    def test_arm_has_no_authority_field_and_flow_is_unchanged(self):
        import json
        status, view = self.op('arm')
        self.assertEqual(status, 202, view)
        self.assertNotIn('authority', json.loads(self.rows('commands', "type='distributed_op'")[0]['payload_json']))

    def test_lease_taken_before_the_first_report_is_adopted(self):
        self.f.lease_action('R', ADMIN, 'release'); self.report()
        self.edge.update(connected=False); self.report()
        self.lease = self.f.lease_action('R', ADMIN, 'acquire', 60)
        self.assertIsNone(self.f.generation_block('R'))
        self.edge.update(connected=True); self.report()
        self.assertEqual(self.op('arm')[0], 202)

    def test_clock_feature_appearing_later_discards_the_lease(self):
        self.central['clock_authority'] = {'enabled': True, 'session': 'clk-new', 'attempts': 0, 'state': 'IDLE'}
        self.report()
        self.assertIsNone(self.f.lease_view('R'))


class Races(b1.Tools):
    """승인 요청·Lease 획득·복구 보고가 겹칠 때의 불변식(스레드). 서버 잠금 안에서 어떤 순서가 나와도 성립해야 한다."""

    def setUp(self):
        super().setUp()
        self.central['clock_authority'] = {'enabled': True, 'session': 'clk-0', 'attempts': 0, 'state': 'IDLE'}
        self.gate['clock_authority_api'] = 1
        self.report()

    def test_no_delivered_arm_ever_carries_a_generation_older_than_the_report_that_delivers_it(self):
        import json
        import threading
        import time
        stop, errors, delivered, requested = threading.Event(), [], [], [0]

        def operator():
            while not stop.is_set():
                try:
                    lease = self.f.lease_action('R', ADMIN, 'acquire', 60)
                    self.f.request_distributed_op('R', ADMIN, {'op': 'arm', 'lease_epoch': lease['epoch']})
                    requested[0] += 1
                except web.ApiError:
                    pass                                         # 거부는 정상(해제·폐기 중·중복)
                except Exception as e:                            # noqa: BLE001
                    errors.append(repr(e))
                time.sleep(0.001)

        thread = threading.Thread(target=operator, daemon=True)
        thread.start()
        try:
            for i in range(600):
                if i % 7 == 3:                                    # 복구·재장애: 횟수와 세션이 차례로 바뀐다
                    clock = self.central['clock_authority']
                    self.central['clock_authority'] = dict(clock, attempts=clock['attempts'] + 1)
                elif i % 7 == 4:
                    clock = self.central['clock_authority']
                    self.central['clock_authority'] = dict(clock, session='clk-%d' % i)
                attempts, session = (self.central['clock_authority'][k] for k in ('attempts', 'session'))
                for c in self.report()['commands']:
                    if c['type'] != 'distributed_op':
                        continue
                    op = c['payload']['op']
                    if op == 'arm':
                        stamp = c['payload'].get('authority') or {}     # 도장 없는 arm도 위반이다
                        delivered.append((stamp.get('attempts'), attempts, stamp.get('clock_session'), session))
                    self.ack(c['command_id'], 'ACCEPTED')
                    self.ack(c['command_id'], 'SUCCEEDED')          # 모의 게이트: armed는 항상 False(폐기 확인이 가능하게)
                time.sleep(0.001)
        finally:
            stop.set()
            thread.join(5)
        self.assertFalse(errors, errors[:3])
        self.assertGreater(len(delivered), 5, (requested, len(delivered)))        # 시험이 실제로 arm을 흘려보냈는가
        stale = [d for d in delivered if (d[0], d[2]) != (d[1], d[3])]
        self.assertEqual(stale, [], 'delivered %d arms' % len(delivered))


class AgentForwarding(unittest.TestCase):
    def edge(self, **recover):
        base = {'enabled': True, 'attempts': 2, 'state': 'IDLE'}
        base.update(recover)
        return {'adapter': {'clock_sync': {'recover': base, 'hb': {'central_session_id': 'abcd1234'}}}}

    def test_forwards_session_and_attempts(self):
        self.assertEqual(da.clock_authority(self.edge(), 0.1),
                         {'enabled': True, 'session': 'abcd1234', 'attempts': 2, 'state': 'IDLE'})

    def test_absent_old_or_malformed_is_not_filled_in(self):
        self.assertIsNone(da.clock_authority(None, None))
        self.assertIsNone(da.clock_authority(self.edge(), 1.5))
        self.assertIsNone(da.clock_authority({'link_connected': False}, 0.1))
        self.assertIsNone(da.clock_authority({'adapter': {'clock_sync': {}}}, 0.1))
        self.assertIsNone(da.clock_authority(self.edge(enabled='true'), 0.1))
        out = da.clock_authority(self.edge(attempts=True, state=3), 0.1)
        self.assertEqual((out['attempts'], out['state']), (None, None))

    def test_arm_authority_is_passed_to_the_gate_unchanged(self):
        import json
        import threading
        from types import SimpleNamespace as NS
        sent = []
        node = object.__new__(da.DistributedAgent)
        node.__dict__.update(lock=threading.RLock(), samples={}, events=[], ops=[], op_pub=NS(publish=lambda m: sent.append(m.data)))
        node.samples['gate'] = (__import__('time').monotonic(), {'central_session': 'cs-1'})
        authority = {'clock_session': 'x', 'attempts': 1, 'server_boot': 'b', 'lease_epoch': 3}
        original, da.String = da.String, lambda data='': NS(data=data)
        try:
            node.distributed_command({'command_id': 'c_1', 'payload': {'op': 'arm', 'central_session': 'cs-1', 'operator': 'admin',
                                                                       'authority': authority}}, lambda *a: None)
        finally:
            da.String = original
        self.assertEqual(json.loads(sent[0])['authority'], authority)


del b1.Authority, b1.RmfDelegation          # 가져온 모듈의 시험을 이 파일에서 다시 돌리지 않는다

if __name__ == '__main__':
    unittest.main()
