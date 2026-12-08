"""[D12] 일반 운영자: 담당 로봇의 임무 취소와 정지 요청(disarm → mapping_stop). 실제 HTTP 처리기·Fleet·SQLite, 게이트 보고는 모의.
임시 시험 계정만 쓴다(실제 auth.json 아님)."""
import time
import unittest

import test_d5_v2_guide as guide
import test_d5_web_contract as web
import test_phase5_guide as baseline
from fleet_server.auth import Principal

MINE = Principal('op-r', 'operator', 'R')
OTHER = Principal('op-x', 'operator', 'X')
VIEWER = Principal('view-r', 'viewer', 'R')          # 로봇이 지정돼도 viewer는 거부


def with_accounts(test):
    previous = test.auth.authenticate
    test.auth.authenticate = lambda header, ip: {'op-R': MINE, 'op-X': OTHER, 'viewer': VIEWER}.get(header) or previous(header, ip)


class Operator(web.Base):
    def setUp(self):
        super().setUp()
        with_accounts(self)

    def cancel(self, mission, who='op-R', request_id='c-1'):
        return self.request('POST', f'/api/v1/missions/{mission}/cancel', who, {'request_id': request_id})

    def stop(self, who='op-R', request_id='s-1', robot='R', body=None):
        return self.request('POST', f'/api/v1/robots/{robot}/stop-request', who, body or {'request_id': request_id})

    def stop_state(self, request_id='s-1', who='op-R'):
        return self.request('GET', f'/api/v1/robots/R/stop-request/{request_id}', who)

    def ops(self):
        return [c for c in self.rows('commands', "type='distributed_op'")]

    def cancels(self):
        return self.rows('commands', "type='cancel_mission'")


class Cancel(Operator):
    def test_assigned_operator_cancels_own_robot_and_retry_is_spaced(self):
        mission, _ = self.delivered_mission()
        status, body = self.cancel(mission)
        self.assertEqual(status, 202, body)
        self.assertEqual(len(self.cancels()), 1)
        self.assertEqual(self.cancel(mission, request_id='c-2')[0], 202)
        self.assertEqual(len(self.cancels()), 1)                                  # 5초 안의 재요청은 새 명령을 만들지 않는다
        events = [e['data_json'] for e in self.rows('events', "kind='operator_mission_cancel'")]
        self.assertTrue(events and 'op-r' in events[0] and mission in str(self.rows('events', "kind='operator_mission_cancel'")))

    def test_unassigned_other_robot_and_viewer_refused(self):
        mission, _ = self.delivered_mission()
        for who in ('operator', 'op-X', 'viewer', 'rmf-unknown'):
            self.assertIn(self.cancel(mission, who=who)[0], (401, 403), who)
        self.assertEqual(self.cancels(), [])

    def test_rmf_mission_not_open_to_operator(self):
        mission, _ = self.delivered_mission()
        self.f.db.x('UPDATE missions SET created_by=? WHERE mission_id=?', ('rmf-R', mission))
        status, body = self.cancel(mission)
        self.assertEqual((status, body['error']['code']), (409, 'operator_cancel_not_enabled'), body)
        self.assertEqual(self.cancels(), [])

    def test_operator_gets_no_other_control(self):
        before = len(self.ops())
        for path, body in (('robots/R/distributed-op', {'op': 'arm'}), ('robots/R/distributed-op', {'op': 'mapping_resume'}),
                           ('robots/R/distributed-op', {'op': 'mapping_pause'}), ('robots/R/lock', {'action': 'force_release'}),
                           ('robots/R/central-map', {'action': 'clear'}), ('missions', {})):
            self.assertIn(self.request('POST', '/api/v1/' + path, 'op-R', body)[0], (403, 409), path)
        self.assertEqual(len(self.ops()), before)
        self.assertEqual(self.rows('missions'), [])


class Stop(Operator):
    def run_commands(self, statuses=('SUCCEEDED', 'SUCCEEDED')):
        commands = [c for c in self.report()['commands'] if c['type'] == 'distributed_op']
        self.assertEqual([c['payload']['op'] for c in commands], ['disarm', 'mapping_stop'])
        for command, status in zip(commands, statuses):
            if status:
                self.ack(command['command_id'], status)
        return commands

    def test_stop_is_two_commands_and_confirmed_only_with_gate_evidence(self):
        status, body = self.stop()
        self.assertEqual((status, body['state']), (202, 'REQUESTED'), body)
        self.assertEqual([c['op'] for c in body['commands']], ['disarm', 'mapping_stop'])
        self.run_commands()
        self.assertEqual(self.stop_state()[1]['state'], 'REQUESTED')              # 명령 성공만으로는 확인 아님(게이트가 아직 arm)
        self.gate.update(armed=False, arm_id=None, mapping='STOPPED', active=None); self.report()
        self.assertEqual(self.stop_state()[1]['state'], 'STOP_CONFIRMED')
        self.assertEqual(self.stop()[1]['duplicate'], True)
        self.assertEqual(len(self.ops()), 2)

    def test_partial_delivery_and_lost_report_are_unconfirmed(self):
        self.stop()
        self.run_commands(('SUCCEEDED', 'REJECTED'))
        self.gate.update(armed=False, mapping='PAUSED'); self.report()
        self.assertEqual(self.stop_state()[1]['state'], 'UNCONFIRMED')
        self.stop(request_id='s-2')
        self.f.db.x("UPDATE meta SET v=replace(v, '\"requested_at\": ', '\"requested_at\": 1') WHERE k LIKE 'stoprequest:%s-2'")
        self.assertEqual(self.stop_state('s-2')[1]['state'], 'REQUESTED')

    def test_offline_not_sent_and_refusals(self):
        self.central['connected'] = False; self.report()
        status, body = self.stop()
        self.assertEqual((status, body['error']['code']), (409, 'central_offline'), body)
        self.assertEqual(self.ops(), [])
        for who, robot in (('operator', 'R'), ('op-X', 'R'), ('viewer', 'R'), ('op-R', 'X')):
            self.assertIn(self.stop(who=who, robot=robot, request_id='z')[0], (403, 404), (who, robot))
        self.assertEqual(self.stop(body={'request_id': 'a', 'op': 'arm'})[0], 400)
        self.assertEqual(self.ops(), [])

    def test_stop_supersedes_an_earlier_undelivered_arm(self):
        self.gate.update(armed=False, arm_id=None); self.report()
        status, arm = self.op('arm')
        self.assertEqual(status, 202, arm)
        self.stop()
        row = self.rows('commands', "command_id='%s'" % arm['command_id'])[0]
        import json
        self.assertEqual(self.f.distributed_op_block('R', json.loads(row['payload_json']), row['seq']), 'SUPERSEDED_BY_STOP')


class GuideCancel(guide.Guide):
    def test_operator_cancel_of_guide_mission_is_not_run_again(self):
        with_accounts(self)
        self.open_service()
        rq = self.ask()[1]['request_id']
        self.report()
        command = self.nav()[0]['command_id']
        self.ack(command, 'EXECUTING'); self.f.housekeeping()
        mission = self.rows('missions')[0]['mission_id']
        status, body = self.request('POST', f'/api/v1/missions/{mission}/cancel', 'op-R', {'request_id': 'g-1'})
        self.assertEqual(status, 202, body)
        self.ack(command, 'CANCELED')
        for _ in range(5):
            self.f.housekeeping(); self.report()
        self.assertEqual(self.request_view(rq)['status'], 'CANCELED')
        self.assertEqual((len(self.rows('missions')), len(self.nav())), (1, 1))


if __name__ == '__main__':
    unittest.main()
