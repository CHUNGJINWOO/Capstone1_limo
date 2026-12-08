"""소켓 연결 없이 실제 핸들러, Fleet DB, RMF 계약을 검증한다."""
import copy
import io
import json
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import test_phase5_guide as baseline
from fleet_server.auth import Auth, Principal, init_tokens
from fleet_server.distributed import runtime_view
from fleet_server.http_api import make_handler
from limo_rmf_adapter.mission_client import MissionApiUnavailable, MissionClient
from limo_rmf_adapter.runner import LINK_OK, MissionRunner


class Http(unittest.TestCase):
    def setUp(self):
        self.fixture = baseline.Guide()
        self.fixture.setUp()
        self.addCleanup(self.fixture.tearDown)
        self.f = self.fixture.f
        self.f.cfg = copy.copy(self.f.cfg)
        self.f.cfg.distributed_d4 = True
        self.rmf = Principal('rmf-R', 'rmf', 'R')
        self.auth = SimpleNamespace(
            locked_out=lambda ip: False, fail={'loopback': []},
            authenticate=lambda header, ip: {'admin': baseline.ADMIN, 'operator': baseline.OPER,
                                             'rmf': self.rmf}.get(header),
            rmf_owner=lambda robot: self.rmf.name if robot == 'R' else None,
        )

    def request(self, method, path, principal='admin', body=None, surface='management', session=None):
        # HTTP 라우터를 직접 호출한다. 접근 제어와 DB 처리 경로는 실제 구현이다.
        handler = make_handler(self.f, self.auth, map_registry=self.fixture.reg, surface=surface,
                               visitor_origin='http://127.0.0.1:18191')
        h = object.__new__(handler)
        raw = json.dumps(body if body is not None else {}).encode()
        h.path, h.client_address = path, ('loopback', 0)
        h.headers = {'Authorization': principal, 'Content-Length': str(len(raw)),
                     'X-Visitor-Session': session}
        h.rfile = io.BytesIO(raw)
        response = []
        h._send = lambda status, payload, *args, **kwargs: response.append((status, payload))
        h._route_inner(method)
        return response[0]

    def test_operator_cannot_write_map_motion_or_admin_api(self):
        paths = ('robots/R/lock', 'robots/R/mapping', 'missions',
                 'robots/R/map-save', 'robots/R/mode', 'guide/destinations',
                 'map-registry/floors')
        for path in paths:
            with self.subTest(path=path):
                self.assertEqual(self.request('POST', '/api/v1/' + path, 'operator')[0], 403)

    def test_rmf_lease_and_admission(self):
        self.f.lease_action('R', baseline.OPER, 'release', None)
        status, lease = self.request('POST', '/api/v1/robots/R/lock', body={
            'action': 'acquire', 'assign_rmf': True, 'ttl_s': 30})
        self.assertLess(status, 300)
        self.assertEqual(lease['owner'], self.rmf.name)
        status, found = self.request('GET', '/api/v1/robots/R/lock', 'rmf')
        self.assertEqual((status, found['lease']['lease_id']), (200, lease['lease_id']))
        self.assertEqual(self.request('POST', '/api/v1/robots/R/lock', 'rmf')[0], 403)
        body = {'robot_id': 'R', 'goal': {'frame_id': 'map', 'x': 0, 'y': 0},
                'idempotency_key': 'rmf:test', 'map_id': 'floor', 'map_version': 'v1'}
        path = '/api/v1/missions'
        self.assertEqual(self.request('POST', path, 'rmf', body)[1]['error']['code'], 'lease_required')
        body.update(lease_epoch=lease['epoch'], lease_id=lease['lease_id'])
        self.assertEqual(self.request('POST', path, 'rmf', dict(body, map_version=None))[1]['error']['code'],
                         'map_binding_required')
        for repeat in range(2):
            self.assertEqual(self.request('POST', path, 'rmf', body)[1]['error']['code'],
                             'central_goal_gate_unavailable')
        self.assertEqual(self.request('POST', path, 'rmf', dict(body, robot_id='other'))[0], 403)
        self.f.db.x("UPDATE locks SET expires_at=? WHERE robot_id='R'", (time.time() - 1,))
        self.assertEqual(self.request('POST', path, 'rmf', body)[1]['error']['code'], 'lease_required')
        self.assertEqual(self.f.db.q('SELECT * FROM missions'), [])

    def test_visitor_own_scope_registered_only_and_revocation(self):
        destination = self.fixture.dest()
        self.f.set_guide_service(baseline.OPER, {'robot_id': 'R', 'enabled': True})
        _, link = self.fixture.visitor()
        token = 'Visitor ' + link['token']
        opts = {'surface': 'visitor', 'session': 'a' * 20}
        path = '/api/v1/visitor/requests'
        d = {'destination_id': destination['destination_id']}
        self.assertEqual(self.request('GET', '/visitor.html')[0], 404)
        self.assertEqual(self.request('GET', '/visitor.html', surface='visitor')[0], 200)
        self.assertEqual(self.request('GET', '/api/v1/visitor/catalog', token)[0], 404)
        for p in ('missions', 'robots/R/mapping', 'robots/R/lock', 'map-registry/floors'):
            self.assertEqual(self.request('POST', '/api/v1/' + p, token, d, **opts)[0], 404)
        self.assertEqual(self.request('GET', '/api/v1/visitor/catalog', 'admin', **opts)[0], 401)
        self.assertEqual(self.request('POST', path, token, dict(d, x=1), **opts)[0], 400)
        status, req = self.request('POST', path, token, d, **opts)
        self.assertEqual((status, req['status'], req['reason']),
                         (201, 'UNAVAILABLE', 'CENTRAL_GOAL_GATE_UNAVAILABLE'))
        own = f"{path}/{req['request_id']}"
        self.assertEqual(self.request('GET', own, token, **opts)[0], 200)
        self.assertEqual(self.request('GET', own, token, surface='visitor', session='b' * 20)[0], 404)
        self.assertEqual(self.request('POST', own + '/cancel', token, {}, surface='visitor', session='b' * 20)[0], 404)
        self.assertEqual(self.request('POST', '/api/v1/visitor-links/' + link['link_id'] + '/revoke')[0], 200)
        self.assertEqual(self.request('GET', own, token, **opts)[0], 401)

    def test_mapping_resume_and_save_have_distinct_blocks(self):
        self.f.lease_action('R', baseline.OPER, 'release', None)
        lease = self.f.lease_action('R', baseline.ADMIN, 'acquire', 60)
        for action, code in (('START', 'central_goal_gate_unavailable'), ('RESUME', 'central_goal_gate_unavailable'),
                             ('SAVE', 'stationary_evidence_unavailable')):
            status, response = self.request('POST', '/api/v1/robots/R/mapping', body={
                'action': action, 'epoch': lease['epoch'], 'idempotency_key': action})
            self.assertEqual((status, response['error']['code']), (409, code))

    def test_persisted_start_and_goal_reservation_are_refused(self):
        old = {'state': 'MAPPING', 'boot': 'a1', 'session_id': 'old',
               'command': {'status': 'QUEUED', 'action': 'START'}}
        with patch.object(self.f, 'operation_status', return_value=old), patch.object(
                self.f, '_mapping_worker_robot'), patch.object(self.f, 'check_session'):
            result = self.f.worker_operation('R', 'a1', {'kind': 'mapping', 'action': 'poll', 'session_id': 'old'})
            self.assertEqual(result, {'command': None, 'renew': False})
            with self.assertRaisesRegex(Exception, 'authorization unavailable'):
                self.f.worker_operation('R', 'a1', {'kind': 'mapping', 'action': 'reserve_goal'})

    def test_real_auth_token_type_and_scope(self):
        from tempfile import TemporaryDirectory
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            init_tokens(root / 'data', root / 'secrets', ['R'])
            self.auth = Auth(root / 'data')
            token = (root / 'secrets/rmf-R.token').read_text().strip()
            principal = self.auth.authenticate('Bearer ' + token)
            self.assertEqual((principal.role, principal.robot_id), ('rmf', 'R'))
            self.assertIsNone(self.auth.authenticate('Visitor ' + token))
            self.assertEqual(self.auth.rmf_owner('R'), 'rmf-R')
            self.assertIsNone(self.auth.rmf_owner('other'))

    def test_stale_payload_does_not_enable_motion(self):
        robot = {'online': True, 'state_ts': time.time(), 'state': {'distributed': {
            'edge': {'connected': True, 'report_age_s': 0, 'epoch': 4, 'sensors': {'lidar': {'age_s': 0}}},
            'central': {'connected': True, 'report_age_s': 0, 'frontier': 'EXPLORATION_COMPLETE'}}}}
        state = runtime_view(robot)
        self.assertEqual((state['edge'], state['sensors']['lidar']['status']), ('ONLINE', 'FRESH'))
        self.assertEqual(state['frontier'], 'EXPLORATION_COMPLETE')
        self.assertFalse(state['drive_authority'])
        robot['state_ts'] -= 20
        stale = runtime_view(robot)
        self.assertEqual((stale['edge'], stale['edge_epoch'], stale['frontier']), ('STALE', None, None))
        robot['online'] = False
        self.assertEqual(runtime_view(robot)['edge'], 'OFFLINE')


class Rmf(unittest.TestCase):
    def setUp(self):
        from tempfile import TemporaryDirectory
        self.tmp = TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.path = str(Path(self.tmp.name) / 'runner.json')
        self.client = Mock()
        self.client.get_me.return_value = {'name': 'rmf-R', 'role': 'rmf'}
        self.client.get_robot.return_value = {'online': True, 'fleet_boot_id': 'fleet-a'}
        self.client.get_lease.return_value = {'owner': 'rmf-R', 'epoch': 7, 'lease_id': 'lease_7',
                                              'remaining_s': 20}
        self.client.list_missions.return_value = []

    def runner(self):
        return MissionRunner(self.client, 'R', self.path, log=lambda message: None)

    def test_client_sends_id_and_epoch(self):
        real = object.__new__(MissionClient)
        real._req = Mock(return_value=(201, {'mission_id': 'sample'}))
        real.create_mission('R', {}, 'request', lease_id='lease_7', lease_epoch=7)
        sent = real._req.call_args.args[2]
        self.assertEqual((sent['lease_id'], sent['lease_epoch'], sent['idempotency_key']),
                         ('lease_7', 7, 'request'))

    def test_lost_reply_is_never_reissued_and_found_mission_is_canceled(self):
        runner = self.runner()
        runner._tick()
        cb = Mock()
        runner.follow_path([(0, 0, 0)], cb)
        self.client.create_mission.side_effect = MissionApiUnavailable('timeout')
        runner._tick()
        request_key = self.client.create_mission.call_args.args[2]
        self.assertEqual(self.client.create_mission.call_args.kwargs,
                         {'lease_id': 'lease_7', 'lease_epoch': 7, 'map_id': None, 'map_version': None})
        self.assertFalse(cb.done.call_args.args[1])
        resumed = self.runner()
        self.assertEqual(resumed.uncertain_key, request_key)
        resumed._tick()
        self.assertEqual(self.client.create_mission.call_count, 1)
        mission = {'mission_id': 'm_111111111111', 'created_by': 'rmf-R', 'status': 'ACCEPTED',
                   'idempotency_key': request_key}
        self.client.list_missions.return_value = [mission]
        self.client.get_mission.return_value = mission
        resumed._foreign_block()
        resumed._tick()
        # 2026-11-29: 취소 요청에는 고정 request_id가 붙는다(서버가 같은 ID의 재전송을 새 명령으로 만들지 않는다).
        self.client.cancel_mission.assert_called_once_with(mission['mission_id'], f"rmf-cancel:R:{mission['mission_id']}:1")
        self.assertEqual(self.client.create_mission.call_count, 1)

    def test_new_fleet_boot_or_lease_epoch_drops_old_path(self):
        for key in ('boot', 'lease'):
            with self.subTest(changed=key):
                runner = self.runner()
                runner._tick()
                self.assertEqual(runner.link, LINK_OK)
                cb = Mock()
                runner.follow_path([(1, 1, 0)], cb)
                if key == 'boot':
                    self.client.get_robot.return_value = {'online': True, 'fleet_boot_id': 'fleet-b'}
                else:
                    self.client.get_lease.return_value.update(epoch=8, lease_id='lease_8')
                runner._tick()
                self.assertEqual(runner.goals, [])
                self.assertFalse(cb.done.call_args.args[1])
        self.client.create_mission.assert_not_called()


if __name__ == '__main__':
    unittest.main()
