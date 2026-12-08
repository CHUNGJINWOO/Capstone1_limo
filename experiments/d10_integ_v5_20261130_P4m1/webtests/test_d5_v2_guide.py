"""분산 방문객(QR 링크) 목적지 안내와 관리자·방문객 권한 분리. 실제 HTTP 처리기·Fleet·SQLite, Central·Agent 보고는 모의."""
import time
import unittest

import test_d5_v2_map as saved
import test_phase5_guide as baseline

SESSION = 'v' * 20


class Guide(saved.Saved):
    FLAG = True

    def setUp(self):
        super().setUp()
        self.f.cfg.distributed_visitor_guide = self.FLAG
        self.addCleanup(setattr, self.f.cfg, 'distributed_visitor_guide', False)
        self.destination = self.fixture.dest()
        self.select(); self.apply()
        self.link = self.fixture.visitor()[1]

    def open_service(self, who=baseline.ADMIN, enabled=True):
        return self.f.set_guide_service(who, {'robot_id': 'R', 'enabled': enabled})

    def visitor(self, method, path, body=None, session=SESSION):
        return self.request(method, '/api/v1/visitor/' + path, 'Visitor ' + self.link['token'], body, surface='visitor', session=session)

    def ask(self, session=SESSION, **over):
        return self.visitor('POST', 'requests', dict({'destination_id': self.destination['destination_id']}, **over), session)

    def request_view(self, rq):
        return self.visitor('GET', 'requests/' + rq)[1]

    def nav(self):
        return self.rows('commands', "type='navigate_to_pose'")


class GuideOff(Guide):
    FLAG = False

    def test_default_configuration_creates_nothing(self):
        self.open_service()
        status, body = self.ask()
        self.assertEqual((body['status'], body['reason']), ('UNAVAILABLE', 'CENTRAL_GOAL_GATE_UNAVAILABLE'))
        self.assertEqual(self.rows('missions'), [])


class GuideAdmission(Guide):
    def test_request_makes_one_mission_under_admin_lease(self):
        self.open_service()
        status, body = self.ask()
        self.assertEqual((status, body['status']), (201, 'ACCEPTED'), body)
        self.report()
        self.assertEqual(len(self.nav()), 1)
        mission = self.rows('missions')[0]
        self.assertEqual(mission['created_by'], baseline.ADMIN.name)
        self.assertNotIn('mission_id', body)                      # 방문객에게 내부 식별자를 보이지 않는다
        self.assertNotIn('robot_id', body)

    def test_only_admin_opens_and_only_when_armed(self):
        from fleet_server.service import ApiError
        self.gate.update(armed=False); self.report()
        with self.assertRaises(ApiError) as caught:
            self.open_service()
        self.assertEqual(caught.exception.code, 'operator_approval_required')
        self.assertEqual(self.ask()[1]['status'], 'UNAVAILABLE')
        self.assertEqual(self.rows('missions'), [])

    def test_visitor_never_arms_or_takes_lease(self):
        self.open_service(); self.ask(); self.report()
        self.assertEqual(self.rows('commands', "type='distributed_op'"), [])
        for path in ('robots/R/distributed-op', 'robots/R/central-map', 'robots/R/lock', 'missions'):
            self.assertIn(self.request('POST', '/api/v1/' + path, 'Visitor ' + self.link['token'], {'op': 'arm'},
                                       surface='visitor', session=SESSION)[0], (401, 403, 404), path)

    def test_visitor_cannot_send_coordinates(self):
        self.open_service()
        self.assertEqual(self.code(self.ask(x=1.0)), 'bad_destination_request')
        self.assertEqual(self.rows('missions'), [])

    def test_changed_approval_or_map_blocks_until_admin_reopens(self):
        cases = {'new_arm': lambda: self.gate.update(arm_id='arm-2'), 'disarm': lambda: self.gate.update(armed=False),
                 'gate_restart': lambda: self.central.update(central_session='cs-new'), 'edge': lambda: self.edge.update(epoch=9),
                 'unlocalized': lambda: self.central.update(localization='UNCONFIRMED'),
                 'other_map': lambda: self.central.update(map_version='zzz'),
                 'mapping': lambda: self.gate.update(mapping='PAUSED'),
                 'lease': lambda: self.f.db.x('UPDATE locks SET expires_at=?', (time.time() - 1,))}
        for name, change in cases.items():
            with self.subTest(change=name):
                self.setUp(); self.open_service(); change(); self.report()
                self.assertEqual(self.ask()[1]['status'], 'UNAVAILABLE', name)
                self.assertEqual(self.rows('missions'), [])

    def test_blocked_request_never_starts_later(self):
        self.open_service()
        self.edge['connected'] = False; self.report()
        rq = self.ask()[1]['request_id']
        self.edge['connected'] = True; self.report()
        for _ in range(3):
            self.f.housekeeping(); self.report()
        self.assertEqual(self.request_view(rq)['status'], 'UNAVAILABLE')
        self.assertEqual(self.rows('missions'), [])

    def test_busy_robot_gives_no_queue(self):
        self.open_service()
        self.ask()
        second = self.ask(session='w' * 20)[1]
        self.assertEqual((second['status'], second['reason']), ('UNAVAILABLE', 'ROBOT_BUSY'))
        self.report()
        self.ack(self.nav()[0]['command_id'], 'SUCCEEDED'); self.f.housekeeping(); self.report()
        self.assertEqual(len(self.rows('missions')), 1)

    def test_leftover_queued_or_received_request_is_not_started(self):
        self.open_service()
        now = time.time() - 60
        for rq, state in (('gr_' + 'a' * 12, 'QUEUED'), ('gr_' + 'b' * 12, 'RECEIVED')):
            self.f.db.x('INSERT INTO guide_requests(request_id,destination_id,link_id,session,status,created_at,updated_at,history_json) '
                        'VALUES(?,?,?,?,?,?,?,?)', (rq, self.destination['destination_id'], 'vl', SESSION, state, now, now, '[]'))
        self.f.housekeeping()
        rows = self.rows('guide_requests')
        self.assertEqual({(r['status'], r['reason']) for r in rows}, {('FAILED', 'NOT_RESENT')})
        self.assertEqual(self.rows('missions'), [])


class GuideOutcome(Guide):
    def running(self):
        self.open_service()
        rq = self.ask()[1]['request_id']
        self.report()
        command = self.nav()[0]['command_id']
        self.ack(command, 'EXECUTING'); self.f.housekeeping()
        self.assertEqual(self.request_view(rq)['status'], 'IN_PROGRESS')
        return rq, command, self.rows('missions')[0]['mission_id']

    def test_cancel_is_pending_until_terminal(self):
        rq, command, mission = self.running()
        self.assertEqual(self.visitor('POST', f'requests/{rq}/cancel', {})[0], 202)
        self.f.housekeeping()
        self.assertEqual(self.request_view(rq)['status'], 'CANCELING')
        self.ack(command, 'CANCELED'); self.f.housekeeping()
        self.assertEqual(self.request_view(rq)['status'], 'CANCELED')

    def test_unknown_outcome_is_not_failed_or_canceled(self):
        rq, command, mission = self.running()
        self.central['central_session'] = 'cs-restarted'; self.report(); self.f.housekeeping()
        view = self.request_view(rq)
        self.assertEqual((view['status'], view['terminal'], view['reason']), ('UNKNOWN', False, 'OUTCOME_UNKNOWN'))
        for _ in range(3):
            self.visitor('POST', f'requests/{rq}/cancel', {})
        self.f.housekeeping()
        self.assertEqual(self.request_view(rq)['status'], 'UNKNOWN')
        self.assertEqual(len(self.rows('commands', "type='cancel_mission'")), 1)
        self.assertEqual(self.ask(session='w' * 20)[1]['status'], 'UNAVAILABLE')

    def test_other_session_cannot_see_or_cancel(self):
        rq, _, _ = self.running()
        self.assertEqual(self.visitor('GET', 'requests/' + rq, session='z' * 20)[0], 404)
        self.assertEqual(self.visitor('POST', f'requests/{rq}/cancel', {}, session='z' * 20)[0], 404)
        self.assertEqual(self.rows('commands', "type='cancel_mission'"), [])


if __name__ == '__main__':
    unittest.main()
