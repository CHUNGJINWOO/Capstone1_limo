"""D5 후속: 일시정지 정책, 불확실 임무 정합성, 지도 일치, RMF 지도 결속, 방문객 분리(소켓·ROS 없음).

동결 후보(W3b7)와 후속 후보에 같은 파일을 돌린다. Existing* 는 양쪽 PASS, Added* 는 동결 후보 FAIL → 후속 PASS를 기대한다.
모의 Agent·게이트·RMF 클라이언트를 쓴다. 로봇·게이트·RMF 런타임의 동작 근거가 아니다.
"""
import importlib
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import Mock

import test_d5_web_contract as web
import test_phase5_guide as baseline


class ExistingPausedPolicy(web.Base):
    """V1 정책: 맵핑 PAUSED에서도 이동(항법·수동)은 막고, 정지·저장·취소는 막지 않는다."""

    def pause(self):
        self.gate['mapping'] = 'PAUSED'; self.report()

    def test_paused_blocks_navigation_from_web_and_rmf(self):
        self.pause()
        self.assertEqual(self.code(self.mission()), 'mapping_active')
        self.f.lease_action('R', baseline.ADMIN, 'release', None)
        _, lease = self.request('POST', '/api/v1/robots/R/lock', body={'action': 'acquire', 'assign_rmf': True, 'ttl_s': 30})
        self.assertEqual(self.code(self.request('POST', '/api/v1/missions', 'rmf', self.mission_body('rmf:p', principal_lease=lease))),
                         'mapping_active')
        self.assertEqual(self.rows('missions'), [])

    def test_paused_blocks_every_manual_and_mode_route(self):
        self.pause()
        epoch = self.lease['epoch']
        for path, body in (('manual-bench', {'action': 'start', 'epoch': epoch}),
                           ('mode', {'target': 'MANUAL', 'epoch': epoch, 'idempotency_key': 'k'}),
                           ('mode', {'target': 'NAVIGATION', 'epoch': epoch, 'idempotency_key': 'k2'}),
                           ('navigation', {'action': 'LOAD', 'epoch': epoch}),
                           ('mapping', {'action': 'RESUME', 'epoch': epoch, 'idempotency_key': 'k3'}),
                           ('slam/start', {'session_id': 's'})):
            with self.subTest(path=path, body=body):
                response = self.request('POST', '/api/v1/robots/R/' + path, body=body)
                self.assertGreaterEqual(response[0], 400, response)
        self.assertEqual(self.rows('commands'), [])

    def test_paused_allows_save_stop_disarm(self):
        self.pause()
        for op, extra in (('save', {'name': 'floor1'}), ('mapping_stop', {}), ('disarm', {})):
            with self.subTest(op=op):
                self.assertEqual(self.op(op, **extra)[0], 202)

    def test_stopped_is_not_paused(self):
        self.gate['mapping'] = 'STOPPED'; self.report()
        self.assertEqual(self.mission()[0], 201)

    def test_cancel_is_never_blocked_by_mapping_state(self):
        mission_id, command_id = self.delivered_mission()
        self.ack(command_id, 'EXECUTING')
        self.gate['mapping'] = 'PAUSED'
        self.assertEqual(self.request('POST', f'/api/v1/missions/{mission_id}/cancel', body={})[0], 202)
        self.assertTrue(any(c['type'] == 'cancel_mission' for c in self.report()['commands']))


class AddedPausedDistinction(web.Base):
    def reason(self, mapping):
        self.gate['mapping'] = mapping; self.report()
        return self.f.mapping_block('R')

    def test_paused_reason_differs_from_running_and_stopped(self):
        self.assertEqual(self.reason('PAUSED'), 'MAPPING_PAUSED_SESSION_OPEN')
        self.assertEqual(self.reason('RUNNING'), 'MAPPING_ACTIVE:RUNNING')
        self.assertIsNone(self.reason('STOPPED'))

    def test_pause_during_mission_still_requests_cancel(self):
        mission_id, command_id = self.delivered_mission()
        self.ack(command_id, 'EXECUTING')
        self.reason('PAUSED')
        self.assertEqual(self.status_of(mission_id), 'CANCELING')


class Uncertain(web.Base):
    def unknown_mission(self):
        mission_id, command_id = self.delivered_mission()
        self.ack(command_id, 'EXECUTING')
        self.ack(command_id, 'RECONCILIATION_REQUIRED', 'central session changed')
        self.central['central_session'] = 'cs-restarted'                     # 게이트가 재시작해 증거가 사라진 상황
        self.gate.update(armed=False, arm_id=None)
        self.f.reconcile('R', 'a1', {}, dict(self.execution)); self.report()
        return mission_id, command_id

    def recover(self, mission_id):
        return self.request('POST', f'/api/v1/missions/{mission_id}/recover', body={'note': 'robot is stationary, gate restarted'})


class ExistingNoEvidence(Uncertain):
    """종료 증거가 없으면 성공·취소 완료로 바꾸지 않고 새 임무도 승인하지 않는다."""

    def test_gate_restart_leaves_mission_unresolved_and_blocks_new_goal(self):
        mission_id, _ = self.unknown_mission()
        for _ in range(3):
            self.f.housekeeping(); self.report()
        self.assertEqual(self.status_of(mission_id), 'RECONCILIATION_REQUIRED')
        self.assertEqual(self.code(self.recover(mission_id)), 'terminal_evidence_missing')
        self.gate.update(armed=True, arm_id='arm-2'); self.report()
        # [D17] 게이트 재시작 전의 Lease는 해제된다. 결과 불명 임무가 남아 있어 다시 획득할 수도 없다(새 목표는 계속 차단).
        self.assertEqual(self.code(self.mission(key='k2')), 'lease_required')
        with self.assertRaises(web.ApiError) as e:
            self.f.lease_action('R', web.baseline.ADMIN, 'acquire', 60)
        self.assertEqual(e.exception.code, 'reconciliation_required')
        self.assertEqual(len(self.rows('commands', "type='navigate_to_pose'")), 1)

    def test_time_and_offline_never_turn_into_success(self):
        mission_id, _ = self.unknown_mission()
        self.f.db.x('UPDATE commands SET expires_at=?', (time.time() - 100,))
        self.f.robots['R']['last_seen'] = time.time() - 600
        self.f.housekeeping()
        self.assertEqual(self.status_of(mission_id), 'RECONCILIATION_REQUIRED')

    def test_undelivered_goal_is_dropped_on_server_contact_loss(self):
        status, view = self.mission()
        self.assertEqual(status, 201)
        self.f.robots['R']['last_seen'] = time.time() - 60
        self.f.housekeeping()
        self.f.reconcile('R', 'a1', {}, dict(self.execution))
        self.assertFalse([c for c in self.report()['commands'] if c['type'] == 'navigate_to_pose'])
        self.assertIn(self.status_of(view['mission_id']), ('FAILED', 'EXPIRED', 'CANCELED', 'REJECTED'))


class AddedCancelOfUncertain(Uncertain):
    """불확실 임무에 취소를 눌러 Agent가 '취소할 것이 없다'고 답해도, 복구 가능한 불확실 상태로 남아야 한다."""

    def test_nothing_to_cancel_keeps_reconciliation_state(self):
        mission_id, command_id = self.unknown_mission()
        self.request('POST', f'/api/v1/missions/{mission_id}/cancel', body={})
        cancel = [c for c in self.report()['commands'] if c['type'] == 'cancel_mission']
        for c in cancel:
            self.ack(c['command_id'], 'REJECTED', 'NOTHING_TO_CANCEL: no tracked goal for this mission')
        self.report()
        self.assertEqual(self.status_of(mission_id), 'RECONCILIATION_REQUIRED')
        self.execution['journal_terminals'] = [{'command_id': command_id, 'mission_id': mission_id, 'terminal_status': 'CANCELED',
                                                'terminal_source': 'central_gate_result'}]
        self.report()
        self.assertEqual(self.recover(mission_id)[0], 200)


class ExistingVisitor(web.Base):
    def test_distributed_visitor_request_is_unavailable_and_creates_nothing(self):
        destination = self.fixture.dest()
        self.f.set_guide_service(baseline.ADMIN, {'robot_id': 'R', 'enabled': True})
        _, link = self.fixture.visitor()
        opts = {'surface': 'visitor', 'session': 'q' * 20}
        status, body = self.request('POST', '/api/v1/visitor/requests', 'Visitor ' + link['token'],
                                    {'destination_id': destination['destination_id']}, **opts)
        self.assertEqual(body.get('status'), 'UNAVAILABLE', (status, body))
        self.report()
        self.assertEqual((self.rows('missions'), self.rows('commands')), ([], []))

    def test_expired_visitor_link_is_rejected(self):
        _, link = self.fixture.visitor()
        self.f.db.x('UPDATE visitor_links SET expires_at=?', (time.time() - 1,))
        response = self.request('GET', '/api/v1/visitor/catalog', 'Visitor ' + link['token'], surface='visitor', session='q' * 20)
        self.assertEqual(response[0], 401, response)

    def test_only_admin_creates_visitor_links(self):
        for who in ('operator', 'rmf'):
            self.assertIn(self.request('POST', '/api/v1/visitor-links', who, {'label': 'x', 'ttl_s': 600})[0], (401, 403), who)


class RmfBase(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(); self.addCleanup(tmp.cleanup)
        self.state = str(Path(tmp.name) / 'r.json')
        self.client = Mock()
        self.client.get_me.return_value = {'name': 'rmf-R', 'role': 'rmf'}
        self.runtime = {'motion_allowed': True, 'map_id': 'floor-a', 'map_version': 'v1', 'central_session': 'cs-1',
                        'edge_boot': 'eb', 'edge_session': 'es', 'edge_epoch': 1}
        self.client.get_robot.side_effect = lambda *a: {'online': True, 'fleet_boot_id': 'f1', 'distributed': dict(self.runtime)}
        self.client.get_lease.return_value = {'owner': 'rmf-R', 'epoch': 7, 'lease_id': 'lease_7', 'remaining_s': 20}
        self.client.list_missions.return_value = []
        self.client.create_mission.return_value = ({'mission_id': 'm_1', 'status': 'QUEUED'}, True)
        self.client.get_mission.return_value = {'mission_id': 'm_1', 'status': 'EXECUTING', 'created_by': 'rmf-R'}
        self.client.cancel_mission.return_value = {'mission_id': 'm_1', 'status': 'CANCELING'}

    def runner(self, **kw):
        from limo_rmf_adapter.runner import MissionRunner
        try:
            return MissionRunner(self.client, 'R', self.state, log=lambda m: None, **kw)
        except TypeError as e:
            self.fail(f'adapter has no map binding option: {e}')


class AddedRmfMapBinding(RmfBase):
    def submit(self, runner):
        runner._tick()
        callback = Mock()
        runner.follow_path([(1.0, 1.0, 0.0)], callback)
        runner._tick(); runner._tick()
        return callback

    def test_matching_map_submits_configured_identity(self):
        self.submit(self.runner(expected_map=('floor-a', 'v1')))
        self.assertEqual(self.client.create_mission.call_count, 1)
        kw = self.client.create_mission.call_args.kwargs
        self.assertEqual((kw['map_id'], kw['map_version']), ('floor-a', 'v1'))

    def test_other_map_is_never_submitted(self):
        for expected in (('floor-b', 'v1'), ('floor-a', 'v2')):
            with self.subTest(expected=expected):
                self.client.create_mission.reset_mock()
                runner = self.runner(expected_map=expected)
                callback = self.submit(runner)
                self.client.create_mission.assert_not_called()
                self.assertEqual(runner.link, 'MAP_BINDING_MISMATCH')
                self.assertFalse(callback.done.call_args.args[1])

    def test_distributed_without_configured_map_is_blocked(self):
        runner = self.runner()
        self.submit(runner)
        self.client.create_mission.assert_not_called()
        self.assertEqual(runner.link, 'MAP_BINDING_UNCONFIGURED')

    def test_map_change_during_mission_cancels_and_reports_failure(self):
        runner = self.runner(expected_map=('floor-a', 'v1'))
        callback = self.submit(runner)
        self.runtime['map_version'] = 'v2'
        runner._tick(); runner._tick()
        self.client.cancel_mission.assert_called()
        self.assertFalse(callback.done.call_args.args[1])
        self.assertEqual(self.client.create_mission.call_count, 1)


class AddedMapIdentity(unittest.TestCase):
    """저장 지도(Registry PGM)와 Central OccupancyGrid의 일치 검사(순수 계산, 아직 서버 경로에 연결하지 않음)."""

    def setUp(self):
        try:
            self.m = importlib.import_module('fleet_server.map_identity')
        except ImportError:
            self.fail('no map identity module')
        w, h = 6, 4
        self.pgm = bytes([254] * w + [0, 254, 254, 205, 254, 0] + [205] * w + [254, 254, 0, 254, 254, 254])  # 행 0 = 위(+y)
        rows = [self.pgm[i * w:(i + 1) * w] for i in range(h)]
        trinary = {254: 0, 0: 100, 205: -1}
        self.cells = [trinary[v] for row in reversed(rows) for v in row]                                       # 격자 행 0 = 아래
        self.reg = self.m.from_pgm(self.pgm, w, h, 0.05, (-1.0, -2.0, 0.0))
        self.args = dict(width=w, height=h, resolution=0.05000000074505806, origin=(-1.0, -2.0, 0.0), frame_id='map')

    def grid(self, cells=None, **over):
        return self.m.from_grid(self.cells if cells is None else cells, **dict(self.args, **over))

    def test_same_map_matches_despite_float32_resolution(self):
        self.assertEqual(self.m.differences(self.reg, self.grid()), [])

    def test_each_difference_is_named(self):
        changed = list(self.cells); changed[0] = 100 if changed[0] != 100 else 0
        cases = (({'cells': changed}, 'CONTENT'), ({'cells': list(reversed(self.cells))}, 'CONTENT'),
                 ({'resolution': 0.1}, 'RESOLUTION'), ({'origin': (-1.0, -2.05, 0.0)}, 'ORIGIN'),
                 ({'origin': (-1.0, -2.0, 0.01)}, 'YAW'), ({'frame_id': 'odom'}, 'FRAME'))
        for over, name in cases:
            with self.subTest(name=name, over=list(over)):
                cells = over.pop('cells', None)
                self.assertIn(name, self.m.differences(self.reg, self.grid(cells, **over)))

    def test_bad_input_is_refused_not_matched(self):
        for bad in (dict(width=7), dict(resolution=0.0), dict(resolution=float('nan')), dict(origin=(0.0, float('inf'), 0.0))):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                self.grid(**bad)

    def test_matches_registry_canonical_pixels(self):
        from fleet_server.map_registry import canonicalize_pgm_pixels
        import hashlib
        self.assertEqual(self.reg['content_sha256'], hashlib.sha256(canonicalize_pgm_pixels(self.pgm)).hexdigest())

    def test_world_cell_round_trip_with_yaw(self):
        meta = dict(self.reg, origin=(1.0, 2.0, 1.5707963267948966))
        x, y = self.m.cell_center(meta, 2, 1)
        self.assertEqual(self.m.world_to_cell(meta, x, y), (2, 1))
        self.assertIsNone(self.m.world_to_cell(meta, 100.0, 100.0))


if __name__ == '__main__':
    unittest.main()
