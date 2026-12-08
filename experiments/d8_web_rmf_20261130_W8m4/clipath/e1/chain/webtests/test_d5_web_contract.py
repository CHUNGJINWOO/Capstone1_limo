"""D5 웹 관제·RMF 계약 시험(소켓·ROS 없음). 실제 HTTP 처리기, Fleet 서비스, SQLite(:memory:)를 쓰고 Agent·게이트 보고만 모의한다.

같은 파일을 기준(base)과 후보에 대해 돌린다. 클래스 이름이 비교의 기준이다.
  Existing* : 기준에 이미 있어야 하는 동작(회귀 확인) — 양쪽 PASS를 기대
  Added*    : 이번 후보가 더한 동작 — 기준 FAIL, 후보 PASS를 기대
모의 보고는 게이트 코드를 실행하지 않는다. 따라서 이 시험의 PASS는 서버 계약의 근거이며 로봇 동작의 근거가 아니다.
"""
import base64
import copy
import time
import unittest
from unittest.mock import Mock

import d8_approval_fixture
import test_d4_integration as d4
import test_phase5_guide as baseline
from fleet_server.service import ApiError, Fleet

PNG = base64.b64encode(b'\x89PNG mock map v1').decode()
PNG2 = base64.b64encode(b'\x89PNG mock map v2').decode()


class Base(unittest.TestCase):
    request = d4.Http.request

    def setUp(self):
        d4.Http.setUp(self)
        self.f.cfg.central_goal_gate = True
        del self.f.dispatch_next                    # 부모 fixture의 무력화를 풀어 실제 전달 경로를 쓴다
        self.f.robots['R'].update(first_seen=time.time(), map_version=None, map_meta=None)
        self.seq = 0
        self.gate = {'state': 'IDLE', 'armed': True, 'arm_id': 'arm-1', 'mapping': 'IDLE', 'block_reasons': [],
                     'drive_authority': False, 'active': None}
        # [D8] 실제 게이트가 실시간 SLAM에 붙이는 값(goal_gate_node: 'slam-' + 세션 앞 12자, 버전 'live')과 Agent의 모드 보고
        self.central = {'connected': True, 'report_age_s': 0, 'central_session': 'cs-1', 'map_id': 'slam-cs-1',
                        'map_version': 'live', 'localization': 'CONFIRMED', 'slam': 'LIVE'}
        self.edge = {'connected': True, 'report_age_s': 0, 'session_id': 'es-1', 'boot_id': 'eb-1', 'epoch': 3, 'sensors': {}}
        self.execution = {'active': None, 'pending_cancel_ids': [], 'nav2_goals': {'known': True, 'publishers': 1, 'active_count': 0}}
        d8_approval_fixture.allow_gate_permit(self.f)                    # [D8] 시험 전용: 게이트 지도 승인 확인이 있다고 가정
        self.f.lease_action('R', baseline.OPER, 'release', None)
        self.lease = self.f.lease_action('R', baseline.ADMIN, 'acquire', 120)
        self.report()

    # ---- 모의 Agent ----
    def state(self):
        central = dict(self.central)
        if self.gate is not None:
            central['goal_gate'] = copy.deepcopy(self.gate)
        return {'mode': 'simulation', 'simulated': True, 'distributed': {'edge': dict(self.edge), 'central': central},
                'execution': copy.deepcopy(self.execution)}

    def report(self):
        self.seq += 1
        return self.f.ingest_state('R', self.seq, self.state(), 'a1')

    def upload_map(self, version=1, png=PNG, frame='map', **meta):
        meta = dict({'version': version, 'width': 4, 'height': 4, 'resolution': 0.05, 'origin_x': 0.0, 'origin_y': 0.0,
                     'origin_yaw': 0.0, 'frame_id': frame}, **meta)
        return self.f.ingest_map('R', version, meta, png)

    # ---- 요청 ----
    def mission_body(self, key='k1', principal_lease=None, **over):
        lease = principal_lease or self.lease
        body = {'robot_id': 'R', 'goal': {'frame_id': 'map', 'x': 1.0, 'y': 0.5, 'yaw_rad': 0.0}, 'idempotency_key': key,
                'lease_id': lease['lease_id'], 'lease_epoch': lease['epoch'], 'map_id': 'slam-cs-1', 'map_version': 'live'}
        body.update(over)
        return body

    def mission(self, key='k1', who='admin', **over):
        return self.request('POST', '/api/v1/missions', who, self.mission_body(key, **over))

    def op(self, op, who='admin', **over):
        return self.request('POST', '/api/v1/robots/R/distributed-op', who,
                            dict({'op': op, 'lease_epoch': self.lease['epoch']}, **over))

    def code(self, response):
        return (response[1].get('error') or {}).get('code')

    def rows(self, table, where='1'):
        return self.f.db.q(f'SELECT * FROM {table} WHERE {where}')

    def navigate_command(self):
        return self.rows('commands', "type='navigate_to_pose'")[0]

    def ack(self, command_id, status, detail=''):
        return self.f.ack_command('R', command_id, status, detail, agent_boot_id='a1')

    def central_restarted(self, change, who=None):
        """[D17] Central 재시작(세션 변경)을 모사한다. 새 게이트는 승인이 없고, 서버는 앞 Lease를 해제한다.
        운영자가 다시 획득한 뒤 시험이 두었던 승인 상태를 되돌린다(새 Lease에 대한 승인의 모사)."""
        armed = None if self.gate is None else self.gate.get('armed')
        if armed:
            self.gate['armed'] = False
        change()
        self.report()
        if self.f.lease_view('R') is None:
            self.lease = self.f.lease_action('R', who or baseline.ADMIN, 'acquire', 120)
        if armed:
            self.gate['armed'] = True
            self.report()

    def rmf_handover(self, ttl=30):
        """[D16 A] 관리자 Lease 해제 → RMF에 지정 → 그 지정 Lease에 대해 관리자가 arm(모의 게이트 반영)."""
        self.gate.update(armed=False, arm_id=None); self.report()
        self.f.lease_action('R', baseline.ADMIN, 'release', None)
        status, lease = self.request('POST', '/api/v1/robots/R/lock', body={'action': 'acquire', 'assign_rmf': True, 'ttl_s': ttl})
        self.assertLess(status, 300, lease)
        status, view = self.request('POST', '/api/v1/robots/R/distributed-op', 'admin', {'op': 'arm', 'lease_epoch': lease['epoch']})
        self.assertEqual(status, 202, view)
        self.report()
        self.gate.update(armed=True, arm_id='arm-1')
        self.ack(view['command_id'], 'ACCEPTED'); self.ack(view['command_id'], 'SUCCEEDED')
        self.report()
        return lease

    def delivered_mission(self):
        status, view = self.mission()
        self.assertEqual(status, 201, view)
        commands = self.report()['commands']
        nav = [c for c in commands if c['type'] == 'navigate_to_pose']
        self.assertEqual(len(nav), 1, commands)
        return view['mission_id'], nav[0]['command_id']

    def status_of(self, mission_id):
        return self.f.mission(mission_id)['status']


class ExistingAdmission(Base):
    """정상 요청·거부·중복·Lease·권한·지도 결속."""

    def test_normal_request_is_queued_and_delivered_but_not_success(self):
        mission_id, command_id = self.delivered_mission()
        self.assertEqual(self.status_of(mission_id), 'DISPATCHED')
        payload = self.navigate_command()
        self.assertNotEqual(payload['status'], 'SUCCEEDED')
        self.ack(command_id, 'ACCEPTED')
        self.ack(command_id, 'EXECUTING')
        self.assertEqual(self.status_of(mission_id), 'EXECUTING')

    def test_http_reply_never_grants_drive_authority(self):
        _, view = self.mission()
        self.assertFalse(view['drive_authority'])

    def test_duplicate_and_replayed_request_make_one_goal(self):
        first = self.mission()
        replay = self.mission()
        self.assertEqual((first[0], replay[0]), (201, 200))
        self.assertEqual(first[1]['mission_id'], replay[1]['mission_id'])
        self.report(); self.report()
        self.assertEqual(len(self.rows('commands', "type='navigate_to_pose'")), 1)

    def test_same_key_with_other_goal_is_conflict(self):
        self.mission()
        other = self.mission(goal={'frame_id': 'map', 'x': 9, 'y': 9})
        self.assertEqual(self.code(other), 'idempotency_conflict')

    def test_second_goal_while_unfinished_is_refused(self):
        self.mission()
        self.assertIn(self.code(self.mission(key='k2')), ('robot_busy', 'central_goal_busy'))

    def test_wrong_map_version_frame_and_coordinates(self):
        for body, code in (({'map_version': 'v0'}, 'map_binding_mismatch'), ({'map_id': 'other'}, 'map_binding_mismatch'),
                           ({'map_id': None}, 'map_binding_required'),
                           ({'goal': {'frame_id': 'odom', 'x': 0, 'y': 0}}, 'bad_goal'),
                           ({'goal': {'frame_id': 'map', 'x': float('nan'), 'y': 0}}, 'bad_goal'),
                           ({'goal': {'frame_id': 'map', 'x': 1e9, 'y': 0}}, 'bad_goal'),
                           ({'goal': {'frame_id': 'map', 'y': 0}}, 'bad_goal')):
            with self.subTest(body=body):
                self.assertEqual(self.code(self.mission(**body)), code)
        self.assertEqual(self.rows('missions'), [])

    def test_blocked_gate_rejects_every_mission(self):
        for change in ({'armed': False}, {'block_reasons': ['LOCALIZATION_INVALID']}, {'arm_id': None}):
            with self.subTest(change=change):
                saved = dict(self.gate); self.gate.update(change); self.report()
                self.assertEqual(self.code(self.mission()), 'central_goal_gate_not_ready')
                self.assertFalse(self.f.robot_view(self.f.robots['R'])['distributed']['motion_allowed'])
                self.gate = saved
        self.assertEqual(self.rows('missions'), [])

    def test_lost_central_or_edge_report_blocks(self):
        for part in ('central', 'edge'):
            with self.subTest(part=part):
                target = getattr(self, part); target['connected'] = False; self.report()
                self.assertEqual(self.code(self.mission()), 'central_goal_gate_not_ready')
                target['connected'] = True

    def test_expired_lease_rejects_new_and_cancels_running(self):
        mission_id, command_id = self.delivered_mission()
        self.ack(command_id, 'EXECUTING')
        self.f.db.x("UPDATE locks SET expires_at=? WHERE robot_id='R'", (time.time() - 1,))
        commands = self.report()['commands']
        self.assertEqual(self.status_of(mission_id), 'CANCELING')          # 취소 요청이지 취소 완료가 아니다
        self.assertTrue(any(c['type'] == 'cancel_mission' for c in commands))
        self.assertEqual(self.code(self.mission(key='k2')), 'lease_required')

    def test_operator_viewer_and_rmf_cannot_operate(self):
        for who in ('operator', 'rmf', 'nobody'):
            with self.subTest(who=who):
                self.assertIn(self.op('arm', who)[0], (401, 403))
        self.assertIn(self.mission(who='operator')[0], (403,))
        self.assertEqual(self.rows('commands'), [])

    def test_rmf_cannot_use_admin_lease_or_other_robot(self):
        self.assertIn(self.code(self.mission(who='rmf')), ('lease_required', 'ownership_conflict'))
        self.assertEqual(self.mission(who='rmf', robot_id='other')[0], 403)

    def test_rmf_with_own_lease_is_admitted_as_guidance(self):
        lease = self.rmf_handover()
        status, view = self.request('POST', '/api/v1/missions', 'rmf', self.mission_body('rmf:1', principal_lease=lease))
        self.assertEqual(status, 201, view)
        nav = self.report()['commands'][0]
        self.assertEqual(nav['payload']['distributed_context']['source'], 'guidance')

    def test_visitor_surface_cannot_reach_operations_and_creates_no_motion(self):
        destination = self.fixture.dest()
        self.f.set_guide_service(baseline.ADMIN, {'robot_id': 'R', 'enabled': True})
        _, link = self.fixture.visitor()
        token = 'Visitor ' + link['token']
        opts = {'surface': 'visitor', 'session': 'v' * 20}
        for path in ('robots/R/distributed-op', 'missions', 'robots/R/lock', 'robots/R/mapping'):
            self.assertEqual(self.request('POST', '/api/v1/' + path, token, {'op': 'arm'}, **opts)[0], 404, path)
        self.request('POST', '/api/v1/visitor/requests', token, {'destination_id': destination['destination_id']}, **opts)
        self.report()
        self.assertEqual(self.rows('commands'), [])
        self.assertEqual(self.rows('missions'), [])

    def test_legacy_motion_routes_stay_locked(self):
        for path in ('robots/R/manual-bench', 'robots/R/services', 'robots/R/gate-reset', 'robots/R/slam/start'):
            with self.subTest(path=path):
                response = self.request('POST', '/api/v1/' + path, body={'session_id': 's', 'action': 'start'})
                self.assertGreaterEqual(response[0], 400, response)
        self.assertEqual(self.rows('commands'), [])


class ExistingResultTruth(Base):
    """취소·실패·단절 때 성공으로 보이지 않는다."""

    def test_cancel_is_pending_until_goal_terminal(self):
        mission_id, command_id = self.delivered_mission()
        self.ack(command_id, 'EXECUTING')
        self.assertEqual(self.request('POST', f'/api/v1/missions/{mission_id}/cancel', body={})[0], 202)
        self.assertEqual(self.status_of(mission_id), 'CANCELING')
        self.ack(command_id, 'CANCELED')
        self.assertEqual(self.status_of(mission_id), 'CANCELED')

    def test_unconfirmed_cancel_becomes_reconciliation(self):
        mission_id, command_id = self.delivered_mission()
        self.ack(command_id, 'EXECUTING')
        self.f.cancel_mission(mission_id, 'admin')
        cancel = [c for c in self.report()['commands'] if c['type'] == 'cancel_mission'][0]
        self.ack(cancel['command_id'], 'FAILED', 'goal terminal: unknown')
        self.assertEqual(self.status_of(mission_id), 'RECONCILIATION_REQUIRED')

    def test_failure_is_final_and_late_success_is_ignored(self):
        mission_id, command_id = self.delivered_mission()
        self.ack(command_id, 'FAILED', 'ABORTED')
        self.assertTrue(self.ack(command_id, 'SUCCEEDED')['duplicate'])
        self.assertEqual(self.status_of(mission_id), 'FAILED')

    def test_offline_marks_unknown_and_reconnect_does_not_resend(self):
        mission_id, command_id = self.delivered_mission()
        self.ack(command_id, 'EXECUTING')
        self.f.robots['R']['last_seen'] = time.time() - 60
        self.f.housekeeping()
        self.assertEqual(self.status_of(mission_id), 'RECONCILIATION_REQUIRED')
        self.f.reconcile('R', 'a1', {}, dict(self.execution))
        commands = self.report()['commands']
        self.assertFalse([c for c in commands if c['type'] == 'navigate_to_pose'])
        self.assertEqual(self.status_of(mission_id), 'RECONCILIATION_REQUIRED')
        self.assertEqual(self.code(self.mission(key='k2')), 'robot_busy')

    def test_server_restart_never_replays_a_goal(self):
        status, view = self.mission()                                # 접수했지만 전달 전
        self.assertEqual(status, 201)
        restarted = Fleet(self.f.db, self.f.cfg)
        restarted.map_registry = self.fixture.reg
        restarted.hello('R', {'boot_id': 'a1', 'protocol_version': 2, 'safety_contract_version': 1})
        restarted.reconcile('R', 'a1', {}, dict(self.execution))
        commands = restarted.ingest_state('R', 1, self.state(), 'a1')['commands']
        self.assertFalse([c for c in commands if c['type'] == 'navigate_to_pose'])
        self.assertNotIn(restarted.mission(view['mission_id'])['status'], ('SUCCEEDED', 'DISPATCHED', 'ACCEPTED', 'EXECUTING'))

    def test_generation_change_before_delivery_drops_goal(self):
        for key, target, value in (('central_session', 'central', 'cs-2'), ('epoch', 'edge', 4), ('map_version', 'central', 'v2')):
            with self.subTest(change=key):
                self.setUp()
                status, view = self.mission()
                self.assertEqual(status, 201)
                # 접수 직후 바로 전달되므로, 전달 전 명령의 재확인 경로를 보려면 Agent가 가져가기 전에 세대를 바꾼다.
                getattr(self, target)[key] = value
                commands = self.report()['commands']
                self.assertFalse([c for c in commands if c['type'] == 'navigate_to_pose'], commands)
                self.assertIn(self.status_of(view['mission_id']), ('FAILED', 'RECONCILIATION_REQUIRED'))


class ExistingRegistry(Base):
    """건물·층·지도 등록 API는 분산 모드에서도 관리자에게 열려 있다. 선택한 저장 지도를 Central에 올리는 경로는 없다(미구현)."""

    def request(self, method, path, principal='admin', body=None, **opts):
        # 지도 등록 본문 읽기는 소켓 시간제한을 쓰므로 껍데기 connection을 더한다(처리기 자체는 실제 코드).
        from unittest.mock import patch
        import fleet_server.http_api as api

        original = api.make_handler

        def with_connection(*args, **kwargs):
            handler = original(*args, **kwargs)
            handler.connection = Mock(gettimeout=Mock(return_value=None))
            return handler
        with patch.object(d4, 'make_handler', with_connection):
            return d4.Http.request(self, method, path, principal, body, **opts)

    def test_admin_registers_and_reads_hierarchy_operator_cannot(self):
        body = {'facility_id': 'fac2', 'name': 'Annex'}
        self.assertEqual(self.request('POST', '/api/v1/map-registry/facilities', 'operator', body)[0], 403)
        response = self.request('POST', '/api/v1/map-registry/facilities', 'admin', body)
        self.assertLess(response[0], 300, response)
        status, listing = self.request('GET', '/api/v1/map-registry/facilities')
        self.assertEqual(status, 200, listing)
        self.assertIn('fac2', str(listing))

    def test_registry_map_id_is_not_a_central_map_binding(self):
        mv = self.fixture.mv['map_version_id']
        self.assertEqual(self.code(self.mission(map_id=mv, map_version=mv)), 'map_binding_mismatch')


class AddedModeExclusion(Base):
    """Mapping과 Navigation의 상호 배제."""

    def test_mapping_states_block_navigation(self):
        for mapping in ('RUNNING', 'PAUSE_REQUESTED', 'PAUSED', 'STOP_REQUESTED', None):
            with self.subTest(mapping=mapping):
                self.gate['mapping'] = mapping; self.report()
                response = self.mission(key=f'k-{mapping}')
                self.assertEqual(self.code(response), 'mapping_active', response)
                view = self.f.robot_view(self.f.robots['R'])['distributed']
                self.assertFalse(view['motion_allowed'])
                self.assertTrue(any(r.startswith(('MAPPING_ACTIVE', 'MAPPING_PAUSED')) for r in view['block_reasons']), view['block_reasons'])
        self.assertEqual(self.rows('missions'), [])

    def test_pending_mapping_start_blocks_navigation_before_gate_report(self):
        self.assertEqual(self.op('mapping_start')[0], 202)
        self.assertEqual(self.code(self.mission()), 'mapping_active')

    def test_mapping_start_refused_while_mission_unfinished(self):
        self.mission()
        self.assertEqual(self.code(self.op('mapping_start')), 'mission_active')
        self.assertEqual(self.code(self.op('mapping_resume')), 'mission_active')

    def test_mapping_turned_on_elsewhere_cancels_running_mission(self):
        mission_id, command_id = self.delivered_mission()
        self.ack(command_id, 'EXECUTING')
        self.gate['mapping'] = 'RUNNING'
        self.report()
        self.assertEqual(self.status_of(mission_id), 'CANCELING')

    def test_stop_direction_needs_no_lease_and_may_repeat(self):
        # 기준에도 있는 동작이지만 중복 차단을 더한 뒤에도 정지 요청이 막히지 않아야 한다.
        self.f.lease_action('R', baseline.ADMIN, 'release', None)
        for op in ('disarm', 'mapping_pause', 'mapping_stop', 'mapping_stop'):
            self.assertEqual(self.op(op)[0], 202, op)

    def test_blocked_drive_refuses_mapping_start_and_resume(self):
        self.gate.update(armed=False); self.report()
        for op in ('mapping_start', 'mapping_resume'):
            response = self.op(op)
            self.assertEqual(self.code(response), 'drive_blocked', response)
            self.assertIn('NOT_ARMED', response[1]['error']['message'])
        self.assertEqual(self.rows('commands'), [])


class AddedDuplicateOps(Base):
    def test_same_opening_op_is_not_queued_twice(self):
        for op in ('arm', 'mapping_start', 'save'):
            with self.subTest(op=op):
                self.setUp()
                extra = {'name': 'm1'} if op == 'save' else {}
                self.assertEqual(self.op(op, **extra)[0], 202)
                self.assertEqual(self.code(self.op(op, **extra)), 'op_in_progress')
                self.assertEqual(len(self.rows('commands', "type='distributed_op'")), 1)

    def test_next_request_allowed_after_terminal_result_without_auto_resend(self):
        _, first = self.op('arm')
        command = self.report()['commands'][0]
        self.ack(command['command_id'], 'FAILED', 'NO_STATE_EVIDENCE_TIMEOUT')
        self.assertEqual(self.report()['commands'], [])
        self.assertEqual(len(self.rows('commands')), 1)
        self.assertEqual(self.op('arm')[0], 202)


class AddedMapView(Base):
    """지도 클릭 목표와 화면 지도의 결속."""

    def test_map_png_is_bound_to_identity(self):
        self.upload_map()
        meta = self.f.map_png('R')[2]
        self.assertEqual((meta.get('bound_map_id'), meta.get('bound_map_version'), meta.get('binding_source')),
                         ('slam-cs-1', 'live', 'server_ingest'))
        self.assertTrue(meta.get('view_sha'))

    def test_agent_cannot_forge_binding_fields(self):
        self.upload_map(bound_map_id='forged', bound_map_version='x')
        self.assertEqual(self.f.map_png('R')[2].get('bound_map_id'), 'slam-cs-1')

    def test_stale_picture_blocks_web_goal_until_new_picture(self):
        self.upload_map()
        # 실시간 지도의 버전은 항상 'live'다. 지도가 바뀌는 실제 경우는 게이트 재시작(새 세션의 slam-<세션> 지도)이다.
        self.central_restarted(lambda: self.central.update(central_session='cs-2', map_id='slam-cs-2'))   # [D17] 재시작 → 제어권 재획득
        response = self.mission(map_id='slam-cs-2')             # 이름은 최신, 그림은 이전
        self.assertEqual(self.code(response), 'map_view_stale', response)
        self.assertFalse(self.f.robot_view(self.f.robots['R'])['distributed'].get('map_view', {}).get('ok', True))
        self.upload_map(2, PNG2)
        self.assertEqual(self.mission(map_id='slam-cs-2')[0], 201)

    def test_non_map_frame_picture_blocks(self):
        self.upload_map(frame='odom')
        self.assertEqual(self.code(self.mission()), 'map_view_stale')

    def test_rmf_goal_is_not_tied_to_web_picture(self):
        self.upload_map(frame='odom')
        lease = self.rmf_handover()
        self.assertEqual(self.request('POST', '/api/v1/missions', 'rmf', self.mission_body('rmf:2', principal_lease=lease))[0], 201)

    def test_agent_supplied_identity_is_used(self):
        self.upload_map(map_id='slam-cs-1', map_version='live')
        self.assertEqual(self.f.map_png('R')[2].get('binding_source'), 'agent_meta')


class AddedPrecheck(Base):
    """분산 모드의 목표 사전 점검(기준은 항상 409라 웹의 임무 생성 버튼이 켜지지 않는다)."""

    def precheck(self):
        return self.request('GET', '/api/v1/robots/R/goal-check?x=1&y=0.5')

    def test_admissible_precheck_is_honest_about_costmap(self):
        status, body = self.precheck()
        self.assertEqual(status, 200, body)
        self.assertEqual((body['ok'], body['costmap_checked'], body['judged_by']), (True, False, 'central_goal_gate'))

    def test_precheck_lists_block_reasons(self):
        self.gate.update(armed=False, mapping='RUNNING'); self.report()
        status, body = self.precheck()
        self.assertEqual((status, body['ok']), (200, False), body)
        self.assertTrue({'NOT_ARMED', 'MAPPING_ACTIVE:RUNNING'} <= set(body['reasons']), body)

    def test_precheck_requires_own_lease(self):
        self.f.lease_action('R', baseline.ADMIN, 'release', None)
        body = self.precheck()[1]
        self.assertIn('LEASE_REQUIRED', body.get('reasons', []), body)

    def test_gate_disabled_precheck_stays_refused(self):
        self.f.cfg.central_goal_gate = False
        self.assertEqual(self.precheck()[0], 409)


class AddedRecovery(Base):
    """분산 RECONCILIATION_REQUIRED 복구: 증거가 있을 때만."""

    def unknown_mission(self):
        mission_id, command_id = self.delivered_mission()
        self.ack(command_id, 'EXECUTING')
        self.ack(command_id, 'RECONCILIATION_REQUIRED', 'CANCEL_UNCONFIRMED')
        self.assertEqual(self.status_of(mission_id), 'RECONCILIATION_REQUIRED')
        self.f.reconcile('R', 'a1', {}, dict(self.execution))
        self.report()
        return mission_id, command_id

    def recover(self, mission_id):
        return self.request('POST', f'/api/v1/missions/{mission_id}/recover',
                            body={'note': 'gate result and stationary robot checked'})

    def evidence(self, mid, cid, **over):
        record = dict({'command_id': cid, 'mission_id': mid, 'terminal_status': 'CANCELED',
                       'terminal_source': 'central_gate_result', 'status': 'RECONCILIATION_REQUIRED'}, **over)
        self.execution['journal_terminals'] = [record]
        self.report()

    def test_without_evidence_refused_with_specific_reason(self):
        mission_id, _ = self.unknown_mission()
        response = self.recover(mission_id)
        self.assertEqual(self.code(response), 'terminal_evidence_missing', response)
        self.assertEqual(self.status_of(mission_id), 'RECONCILIATION_REQUIRED')

    def test_gate_terminal_evidence_recovers_to_reported_result(self):
        mission_id, command_id = self.unknown_mission()
        self.evidence(mission_id, command_id)
        response = self.recover(mission_id)
        self.assertEqual(response[0], 200, response)
        self.assertEqual(self.status_of(mission_id), 'CANCELED')
        self.assertIn(command_id, self.report()['recovered_commands'])
        self.assertFalse([c for c in self.report()['commands'] if c['type'] == 'navigate_to_pose'])

    def test_wrong_or_busy_evidence_is_refused(self):
        cases = (('other mission', {'mission_id': 'm_000000000000'}, {}, 'terminal_evidence_missing'),
                 ('other source', {'terminal_source': 'agent_guess'}, {}, 'terminal_evidence_missing'),
                 ('not terminal', {'terminal_status': 'EXECUTING'}, {}, 'terminal_evidence_missing'),
                 ('gate busy', {}, {'state': 'ACTIVE'}, 'goal_still_active'))
        for name, record, gate, code in cases:
            with self.subTest(name=name):
                self.setUp()
                mission_id, command_id = self.unknown_mission()
                self.gate.update(gate)
                self.evidence(mission_id, command_id, **record)
                self.assertEqual(self.code(self.recover(mission_id)), code)
                self.assertEqual(self.status_of(mission_id), 'RECONCILIATION_REQUIRED')


class ExistingRmfBlocked(Base):
    """RMF 어댑터(실제 코드) + 모의 클라이언트: 서버 거부·차단이 성공으로 전달되지 않는다."""

    def test_rejected_submit_is_reported_as_not_successful_and_not_retried(self):
        from limo_rmf_adapter.runner import MissionRunner
        from tempfile import TemporaryDirectory
        from pathlib import Path
        try:
            from limo_rmf_adapter.mission_client import MissionApiError
        except ImportError:
            self.skipTest('MissionApiError not exported')
        with TemporaryDirectory() as tmp:
            client = Mock()
            client.get_me.return_value = {'name': 'rmf-R', 'role': 'rmf'}
            client.get_robot.return_value = {'online': True, 'fleet_boot_id': 'f1'}
            client.get_lease.return_value = {'owner': 'rmf-R', 'epoch': 7, 'lease_id': 'lease_7', 'remaining_s': 20}
            client.list_missions.return_value = []
            error = MissionApiError.__new__(MissionApiError)
            Exception.__init__(error, 'mapping_active')
            error.status, error.code, error.message = 409, 'mapping_active', 'MAPPING_ACTIVE:RUNNING'
            client.create_mission.side_effect = error
            runner = MissionRunner(client, 'R', str(Path(tmp) / 'r.json'), log=lambda m: None)
            runner._tick()
            callback = Mock()
            runner.follow_path([(1, 1, 0)], callback)
            runner._tick(); runner._tick()
            self.assertEqual(client.create_mission.call_count, 1)
            self.assertFalse(callback.done.call_args.args[1])


if __name__ == '__main__':
    unittest.main()
