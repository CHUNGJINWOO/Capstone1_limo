"""[D8] 지도 승인 경계·맵핑 시작/재개 조건·운영 요청 결과 귀속·분산 SAVE 등록. 소켓·ROS 없음.

실제 HTTP 처리기, Fleet 서비스, SQLite, Map Registry(임시 폴더), Agent 어댑터, 게이트 판정 코드를 쓰고 ROS 통신·저장 도구만 모의한다.
이 시험의 PASS는 서버·Agent 계약의 근거이며 ROS·로봇 동작의 근거가 아니다.
"""
import hashlib
import io
import json
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace as NS

import d8_approval_fixture
import test_d5_v2_mapping_chain as chain
import test_d5_v2_map as saved
import test_d5_web_contract as web
from fleet_server import http_api
from fleet_server.auth import Principal
from limo_robot_agent import distributed_adapter as da_module

AGENT = Principal('agent-R', 'agent', 'R')


class Unverified(saved.Saved):
    """UNVERIFIED 등록 지도: 등록·조회·표시만. 선택·위치추정 시험·주행은 열리지 않는다(2026-11-30 사용자 결정)."""

    def setUp(self):
        super().setUp()
        reg = self.fixture.reg
        original = self.fixture.mv
        pgm = bytearray(reg.read_bundle_file(self.mvid, 'map.pgm'))
        pgm[-1] = 254 if pgm[-1] != 254 else 0                     # 내용이 다른 새 버전(UNVERIFIED)
        made = reg.register_map_bundle(floor_id=original['floor_id'], label='unverified', pgm_bytes=bytes(pgm),
                                       yaml_bytes=reg.read_bundle_file(self.mvid, 'map.yaml'), source_mode='SLAM_SAVED_BUNDLE',
                                       actor='t', actor_role='admin')
        self.verified_id, self.mvid = self.mvid, made['map_version']['map_version_id']
        parsed = saved.parse_pgm_p5(reg.read_bundle_file(self.mvid, 'map.pgm'))
        self.w, self.h, self.cells = parsed['width'], parsed['height'], parsed['canonical_bytes']

    def verify(self):
        self.fixture.reg.verify_map_version(self.mvid, status='VERIFIED', evidence={'method': 'unit'}, actor='t',
                                            actor_role='admin', reason='unit')
        d8_approval_fixture.prove(self.fixture.reg, self.mvid)

    def saved_mode_without_selection(self):
        """선택이 거부됐는데도 Central을 그 지도의 저장 지도 모드로 띄운 상황."""
        self.central.update(slam='SAVED_MAP', map_id=self.mvid, map_version='v-any', localization='CONFIRMED'); self.report()

    def test_unverified_map_is_listed_but_cannot_be_selected_localized_or_driven(self):
        status, body = self.request('GET', '/api/v1/map-registry/maps?floor_id=' + self.fixture.mv['floor_id'], 'admin')
        self.assertEqual(status, 200)
        self.assertEqual(self.code(self.select()), 'map_not_verified')
        self.assertIsNone(self.f.central_map_selection('R'))
        self.saved_mode_without_selection()
        self.assertEqual(self.view()['state'], 'SELECTION_REQUIRED')
        self.assertEqual(self.code(self.op('confirm_localization')), 'saved_map_not_ready')
        self.assertEqual(self.code(self.op('arm')), 'saved_map_not_ready')
        self.assertNotEqual(self.go('u1')[0], 201)
        self.assertEqual(self.rows('missions'), [])

    def test_rmf_mission_is_refused_after_verification_is_revoked(self):
        self.verify(); self.assertEqual(self.select()[0], 202); self.apply()
        self.fixture.reg.revoke_map_verification(self.mvid, reason='unit revoke', actor='t', actor_role='admin')
        self.report()
        # [D16] 해제할 때 승인이 남아 있으면 서버가 폐기한다. 모의 게이트를 해제 상태로 인계한 뒤 다시 승인 상태로 둔다
        # (폐기된 지도에서는 실제 arm이 거부된다. 이 시험이 보는 것은 RMF 임무의 거부다).
        self.gate.update(armed=False); self.report()
        self.f.lease_action('R', web.baseline.ADMIN, 'release', None)
        status, lease = self.request('POST', '/api/v1/robots/R/lock', 'admin', {'action': 'acquire', 'assign_rmf': True, 'ttl_s': 60})
        self.assertLess(status, 300, lease)
        self.gate.update(armed=True); self.report()
        body = self.mission_body('rmf:1', principal_lease=lease, map_id=self.central['map_id'], map_version=self.central['map_version'])
        self.assertEqual(self.code(self.request('POST', '/api/v1/missions', 'rmf', body)), 'saved_map_not_ready')
        self.assertEqual(self.rows('missions'), [])

    def test_verification_opens_and_revocation_closes_and_cancels(self):
        self.assertEqual(self.code(self.select()), 'map_not_verified')
        self.verify()
        self.assertEqual(self.select()[0], 202); self.apply()
        self.assertEqual(self.view()['state'], 'READY')
        status, view = self.go('ok')
        self.assertEqual(status, 201, view)
        command = [c for c in self.report()['commands'] if c['type'] == 'navigate_to_pose'][0]
        self.ack(command['command_id'], 'ACCEPTED'); self.ack(command['command_id'], 'EXECUTING')
        self.fixture.reg.revoke_map_verification(self.mvid, reason='unit revoke', actor='t', actor_role='admin')
        commands = self.report()['commands']
        self.assertEqual(self.view()['state'], 'REGISTRY_MAP_REVOKED')
        self.report()
        self.assertEqual([c['type'] for c in self.rows('commands', "type='cancel_mission'")], ['cancel_mission'], commands)
        self.assertNotEqual(self.status_of(view['mission_id']), 'SUCCEEDED')

    def test_saved_map_mode_without_selection_is_blocked(self):
        self.central.update(slam='SAVED_MAP'); self.report()
        self.assertEqual(self.view()['state'], 'SELECTION_REQUIRED')
        self.assertEqual(self.code(self.op('arm')), 'saved_map_not_ready')
        self.central.update(slam='LIVE'); self.report()
        self.assertEqual(self.view()['state'], 'NONE')


class MappingState(chain.Chain):
    """시작은 IDLE/STOPPED에서만, 재개는 정지가 확인된 PAUSED에서만."""

    def pause_requested(self):
        self.operate('arm'); self.operate('mapping_start')
        self.still = False
        self.operate('mapping_pause')
        self.assertEqual(self.mapping(), 'PAUSE_REQUESTED')

    def test_resume_and_start_are_refused_while_pause_is_unconfirmed(self):
        self.pause_requested()
        for op in ('mapping_resume', 'mapping_start'):
            response = self.op(op)
            self.assertEqual((response[0], self.code(response)), (409, 'mapping_state_conflict'), op)
        self.assertEqual(self.mapping(), 'PAUSE_REQUESTED')
        self.still = True; self.step(7)
        self.assertEqual(self.mapping(), 'PAUSED')
        self.assertEqual(self.code(self.op('mapping_start')), 'mapping_state_conflict')
        self.assertEqual(self.operate('mapping_resume')[1]['status'], 'SUCCEEDED')

    def test_stop_stays_available_in_every_state(self):
        self.pause_requested()
        self.assertEqual(self.op('mapping_stop')[0], 202)

    def test_state_change_before_delivery_rejects_the_queued_resume(self):
        self.operate('arm'); self.operate('mapping_start'); self.operate('mapping_pause')
        self.assertEqual(self.mapping(), 'PAUSED')
        status, body = self.op('mapping_resume')
        self.assertEqual(status, 202, body)
        self.gate = dict(self.gate, mapping='PAUSE_REQUESTED')
        self.assertEqual([c for c in self.report()['commands'] if c['command_id'] == body['command_id']], [])
        row = self.rows('commands', "command_id='%s'" % body['command_id'])[0]
        self.assertEqual(row['status'], 'REJECTED'); self.assertIn('MAPPING_NOT_PAUSED', row['detail'])


class Attribution(unittest.TestCase):
    """게이트 거부 사건은 그 운영 요청의 것만 실패로 만든다."""

    def test_rejections_match_their_own_operation(self):
        match = da_module.op_rejection
        resume = {'type': 'mapping_rejected', 'op': 'resume', 'code': 'NOT_PAUSED'}
        self.assertEqual(match({'op': 'mapping_resume'}, resume), 'NOT_PAUSED')
        for op in ('mapping_pause', 'mapping_stop', 'mapping_start', 'arm', 'save', 'disarm', 'confirm_localization'):
            self.assertIsNone(match({'op': op}, resume), op)
        self.assertEqual(match({'op': 'arm'}, {'type': 'arm_rejected', 'code': 'X'}), 'X')
        self.assertIsNone(match({'op': 'mapping_stop'}, {'type': 'arm_rejected', 'code': 'X'}))
        self.assertEqual(match({'op': 'save'}, {'type': 'save_rejected', 'code': 'SAVE_TARGET_EXISTS'}), 'SAVE_TARGET_EXISTS')

    def test_pending_pause_survives_a_rejected_resume(self):
        c = MappingState('test_stop_stays_available_in_every_state')
        c.setUp()
        try:
            c.pause_requested()
            c.node.events.append({'type': 'mapping_rejected', 'op': 'resume', 'code': 'NOT_PAUSED'})
            c.step(2)
            self.assertEqual([r['status'] for r in c.rows('commands', "type='distributed_op'") if '"mapping_pause"' in r['payload_json']],
                             ['ACCEPTED'])
        finally:
            c.doCleanups()


class SaveRegistration(chain.Chain):
    """층을 지정한 SAVE: 게이트가 저장한 파일을 Agent가 올려 UNVERIFIED로 등록한다."""

    def setUp(self):
        super().setUp()
        previous = self.auth.authenticate
        self.auth.authenticate = lambda header, ip: AGENT if header == 'agent' else previous(header, ip)
        temp = tempfile.TemporaryDirectory(); self.addCleanup(temp.cleanup)
        self.dir = Path(temp.name)
        self.floor = self.fixture.mv['floor_id']
        self.node.core = NS(robot_id='R', boot_id='a1', connected=False, lease=None, last_state_ok_mono=None, seen={},
                            lock=threading.RLock(), log=lambda s: None, record_command_meta=lambda *a, **k: None,
                            is_execution_allowed=lambda *a, **k: False, http=NS(post=self.post))
        self.posts, self.fail_post, self.tamper = [], None, False

    def request(self, method, path, principal='admin', body=None, **kw):
        """업로드 경로는 본문을 소켓 시한과 함께 읽는다. 부모의 라우터 호출에 시한 설정만 받는 연결 객체를 더한다."""
        handler = http_api.make_handler(self.f, self.auth, map_registry=self.fixture.reg)
        h = object.__new__(handler)
        raw = json.dumps(body if body is not None else {}).encode()
        h.path, h.client_address = path, ('loopback', 0)
        h.headers = {'Authorization': principal, 'Content-Length': str(len(raw))}
        h.rfile, h.connection = io.BytesIO(raw), NS(gettimeout=lambda: None, settimeout=lambda seconds: None)
        response = []
        h._send = lambda status, payload, *args, **kwargs: response.append((status, payload))
        h._route_inner(method)
        return response[0]

    def post(self, path, body, timeout=None):
        if self.fail_post:
            raise RuntimeError(self.fail_post)
        status, reply = self.request('POST', '/api/v1' + path, 'agent', body)
        self.posts.append((status, reply, body))
        if status >= 300:
            raise RuntimeError('HTTP %s %s' % (status, (reply.get('error') or {}).get('code')))
        return reply

    def write_map(self, name, free_thresh='0.196'):
        """map_saver_cli가 남기는 것과 같은 이름·형식."""
        pgm = b'P5\n4 4\n255\n' + bytes([254, 254, 0, 205] * 4)
        yaml = ('image: %s.pgm\nmode: trinary\nresolution: 0.05\norigin: [-1.0, -1.0, 0]\nnegate: 0\noccupied_thresh: 0.65\n'
                'free_thresh: %s\n' % (name, free_thresh)).encode()
        (self.dir / (name + '.pgm')).write_bytes(pgm); (self.dir / (name + '.yaml')).write_bytes(yaml)
        base = str(self.dir / name)
        files = {name + ext: hashlib.sha256(data).hexdigest() for ext, data in (('.yaml', yaml), ('.pgm', pgm))}
        if self.tamper:
            (self.dir / (name + '.pgm')).write_bytes(pgm + b'x')
        return {'type': 'save_result', 'ok': True, 'path': base, 'grid_hash': 'g1', 'files': files}

    def on_operator(self, message):
        d = json.loads(message.data)
        self.g.s = self.gate_input()
        if d['op'] == 'save' and self.g.save_allowed() is None:
            self.node.events.append(self.write_map(d['name'], getattr(self, 'free_thresh', '0.196')))
        else:
            super().on_operator(message)

    def save(self, name='floor_a', **over):
        status, body = self.op('save', name=name, **over)
        if status != 202:
            return status, body
        for _ in range(40):
            self.step()
            result = self.request('GET', f"/api/v1/robots/R/distributed-op/{body['command_id']}")[1]
            if result['status'] in ('SUCCEEDED', 'FAILED', 'REJECTED'):
                break
            time.sleep(0.02)
        return status, dict(result, command_id=body['command_id'])

    def versions(self):
        return self.fixture.reg.q("SELECT * FROM map_versions WHERE label LIKE 'dsave_%'")

    def test_floor_save_registers_one_unverified_version(self):
        result = self.save(floor_id=self.floor)[1]
        self.assertEqual(result['status'], 'SUCCEEDED', result)
        rows = self.versions()
        self.assertEqual([(r['verification_status'], r['source_mode'], r['posegraph_sha256']) for r in rows],
                         [('UNVERIFIED', 'SLAM_SAVED_BUNDLE', None)])
        mvid = rows[0]['map_version_id']
        self.assertIn(mvid, result['detail']); self.assertIn('UNVERIFIED', result['detail'])
        self.assertTrue(self.fixture.reg.verify_bundle_integrity(mvid)['ok'])
        self.assertIn(b'image: map.pgm', self.fixture.reg.read_bundle_file(mvid, 'map.yaml'))
        replay = self.request('POST', '/api/v1/agent/distributed-save', 'agent', self.posts[0][2])
        self.assertEqual((replay[0], replay[1]['duplicate'], len(self.versions())), (200, True, 1), replay)

    def test_longest_name_registers_and_is_marked_raster_only(self):
        name = 'n' * 64
        result = self.save(name, floor_id=self.floor)[1]
        self.assertEqual(result['status'], 'SUCCEEDED', result); self.assertIn('복구 불가', result['detail'])
        row = self.versions()[0]
        self.assertEqual(len(row['label']), 64)
        evidence = json.loads(row['verification_evidence_json'])
        self.assertEqual((evidence['restore_capability'], evidence['saved_name']), ('RASTER_ONLY_NOT_RESTORABLE', name))

    def test_save_without_floor_says_not_registered(self):
        result = self.save()[1]
        self.assertEqual(result['status'], 'SUCCEEDED', result); self.assertIn('Registry 미등록', result['detail'])
        self.assertEqual((self.posts, self.versions()), ([], []))

    def test_upload_failure_is_reported_as_saved_but_not_registered(self):
        self.fail_post = 'connection refused'
        result = self.save(floor_id=self.floor)[1]
        self.assertEqual(result['status'], 'FAILED', result); self.assertIn('SAVED_NOT_REGISTERED', result['detail'])
        self.assertEqual(self.versions(), [])

    def test_file_changed_after_gate_hash_is_not_uploaded(self):
        self.tamper = True
        result = self.save(floor_id=self.floor)[1]
        self.assertIn('HASH_MISMATCH', result['detail'], result)
        self.assertEqual((self.posts, self.versions()), ([], []))

    def test_unknown_as_free_threshold_is_refused(self):
        self.free_thresh = '0.25'
        result = self.save(floor_id=self.floor)[1]
        self.assertEqual(result['status'], 'FAILED', result); self.assertIn('SAVED_NOT_REGISTERED', result['detail'])
        self.assertEqual(self.versions(), [])

    def test_bad_floor_and_misplaced_target_are_refused_before_delivery(self):
        self.assertEqual(self.code(self.op('save', name='x', floor_id='fl_missing')), 'invalid_floor')
        self.assertEqual(self.code(self.op('save', name='x', area_id='ar_1')), 'invalid_floor')
        self.assertEqual(self.code(self.op('disarm', floor_id=self.floor)), 'bad_op')
        self.assertEqual(self.rows('commands', "type='distributed_op'"), [])

    def test_upload_needs_the_owning_agent_command(self):
        result = self.save(floor_id=self.floor)[1]
        body = dict(self.posts[0][2], command_id='c_other')
        self.assertEqual(self.code(self.request('POST', '/api/v1/agent/distributed-save', 'agent', body)), 'invalid_save_command')
        for who in ('admin', 'operator', 'rmf'):
            self.assertEqual(self.request('POST', '/api/v1/agent/distributed-save', who, self.posts[0][2])[0], 403, who)
        self.assertEqual(result['status'], 'SUCCEEDED')

    def test_corrupt_transfer_is_refused(self):
        self.save(floor_id=self.floor)
        body = dict(self.posts[0][2], gate_sha256={'yaml_sha256': '0' * 64, 'pgm_sha256': '0' * 64})
        self.assertEqual(self.code(self.request('POST', '/api/v1/agent/distributed-save', 'agent', body)), 'transfer_corrupt')


class RmfAvailability(unittest.TestCase):
    """RMF 어댑터: 새 목표 차단 중에는 입찰을 받지 않는다."""

    def test_bid_is_refused_while_new_goals_are_blocked(self):
        from limo_rmf_adapter import runner as rr
        temp = tempfile.TemporaryDirectory(); self.addCleanup(temp.cleanup)
        r = rr.MissionRunner(NS(), 'R', str(Path(temp.name) / 'state.json'), log=lambda s: None)
        r.link, r.lease_id, r.lease_deadline = rr.LINK_OK, 'lease_1', time.monotonic() + 30
        r._foreign_block = lambda: None
        r.robot = {'distributed': {'motion_allowed': True, 'new_goal_block': None}}
        self.assertEqual(r.check_available_now(), (True, None))
        r.robot['distributed']['new_goal_block'] = 'NEW_GOAL_EVIDENCE:safety:EDGE_SAFETY_BLOCKED:STALL_PENDING'
        ok, why = r.check_available_now()
        self.assertFalse(ok); self.assertIn('STALL_PENDING', why)

if __name__ == '__main__':
    unittest.main()
