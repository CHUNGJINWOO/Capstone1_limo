"""[D8 지도 승인] 평가 → 검토 승인 → 주행 조건, 그리고 주요 거부. 소켓·ROS 없음.

실제 HTTP 처리기·Fleet·SQLite·Map Registry를 쓰고 평가 정책·근거·게이트 확인은 합성(시험 전용)이다. 실제 지도의 품질이나 게이트
동작을 확인하지 않는다.
"""
import io
import json
import time
import unittest
import urllib.parse
from types import SimpleNamespace as NS

import d8_approval_fixture as fx
import test_d5_v2_map as saved
import test_safety_context_v1 as legacy
from fleet_server import http_api, map_approval

BASE = '/api/v1/map-registry/maps/'


class Approval(saved.Saved):
    """대상은 근거가 없는 UNVERIFIED 지도다."""

    def setUp(self):
        super().setUp()
        self.reg = self.fixture.reg
        self.mvid = self.fixture.unv['map_version_id']
        pgm = saved.parse_pgm_p5(self.reg.read_bundle_file(self.mvid, 'map.pgm'))
        self.w, self.h, self.cells = pgm['width'], pgm['height'], pgm['canonical_bytes']

    def request(self, method, path, principal='admin', body=None, surface='management', session=None, raw=None):
        handler = http_api.make_handler(self.f, self.auth, map_registry=self.fixture.reg, surface=surface,
                                        visitor_origin='http://127.0.0.1:18191')
        h = object.__new__(handler)
        raw = raw if raw is not None else json.dumps(body if body is not None else {}).encode()
        h.path, h.client_address = path, ('loopback', 0)
        h.headers = {'Authorization': principal, 'Content-Length': str(len(raw)), 'X-Visitor-Session': session}
        h.rfile, h.connection = io.BytesIO(raw), NS(gettimeout=lambda: None, settimeout=lambda seconds: None)
        response = []
        h._send = lambda status, payload, *args, **kwargs: response.append((status, payload))
        h._route_inner(method)
        return response[0]

    def url(self, action, mvid=None):
        return BASE + urllib.parse.quote(mvid or self.mvid, safe='') + '/' + action     # ID의 '#'은 %23으로

    def post(self, action, body, who='admin', mvid=None):
        return self.request('POST', self.url(action, mvid), who, body)

    def evaluate(self, **over):
        status, body = self.post('evaluations', fx.evaluation_body(**over))
        self.assertEqual(status, 201, body)
        return body

    def approve(self, evaluation, **over):
        return self.post('approve', fx.approval_body(evaluation['evaluation_id'], **over))

    def status_view(self):
        return self.request('GET', self.url('approval'))[1]

    def approved(self):
        evaluation = self.evaluate()
        status, body = self.approve(evaluation)
        self.assertEqual((status, body.get('current_problem')), (200, None), body)
        return evaluation


class NormalFlow(Approval):
    def test_evaluate_review_then_drive_in_simulation(self):
        self.assertEqual(self.code(self.select()), 'map_not_verified')
        evaluation = self.evaluate()
        self.assertEqual(evaluation['verdict'], 'PASS')
        self.assertEqual(self.code(self.select()), 'map_not_verified')       # 통과한 평가만으로는 열리지 않는다
        self.assertEqual(self.approve(evaluation)[0], 200)
        view = self.status_view()
        self.assertEqual((view['approval'], view['verification_status'], view['drivable'], view['gate_check']),
                         ('APPROVED_SIMULATION', 'VERIFIED', False, 'PER_ARM'))     # [D12] 게이트 허가 구현
        self.assertEqual(self.select()[0], 202)
        self.apply()
        self.assertEqual(self.view()['state'], 'READY')
        status, body = self.go('approved')
        self.assertEqual(status, 201, body)


class NoProof(Approval):
    def test_product_has_no_policy_so_nothing_passes(self):
        self.reg.approval_policies = {}
        evaluation = self.evaluate()
        self.assertEqual((evaluation['verdict'], evaluation['reasons']), ('INCONCLUSIVE', ['NO_ACTIVE_POLICY']))
        self.assertEqual(self.code(self.approve(evaluation)), 'evaluation_not_passed')

    def test_status_text_alone_does_not_open_driving(self):
        self.reg.verify_map_version(self.mvid, status='VERIFIED', evidence={'method': 'unit'}, actor='t', actor_role='admin', reason='unit')
        self.assertEqual(self.status_view()['approval'], 'NOT_APPROVED')
        self.assertEqual(self.code(self.select()), 'map_not_verified')
        self.central.update(slam='SAVED_MAP', map_id=self.mvid, map_version='v', localization='CONFIRMED'); self.report()
        self.assertEqual(self.code(self.op('arm')), 'saved_map_not_ready')

    def test_direct_verified_registration_is_unproven(self):
        """VERIFIED 직접 등록은 아직 쓸 수 있지만(후속 개선) 승인 근거가 없어 주행에 쓰이지 않는다."""
        pgm = bytearray(self.reg.read_bundle_file(self.mvid, 'map.pgm'))
        pgm[-1] = 254 if pgm[-1] != 254 else 0
        made = self.reg.register_map_bundle(floor_id=self.fixture.mv['floor_id'], label='direct', pgm_bytes=bytes(pgm),
                                            yaml_bytes=self.reg.read_bundle_file(self.mvid, 'map.yaml'), source_mode='IMPORTED_STATIC',
                                            verification_status='VERIFIED', verification_evidence={'method': 'x'}, actor='t', actor_role='admin')
        mvid = made['map_version']['map_version_id']
        self.assertEqual(self.reg.get_map_version(mvid)['verification_status'], 'VERIFIED')
        self.assertIsNotNone(self.f.map_proof_problem(mvid, 'SIMULATION'))
        self.assertEqual(self.code(self.select(mvid=mvid)), 'map_not_verified')

    def test_gate_permit_missing_keeps_arm_and_missions_closed(self):
        self.approved()
        del self.f.gate_map_permit_problem                                   # 제품의 기본 판정
        self.assertEqual(self.select()[0], 202)
        self.apply()
        self.assertEqual(self.view()['state'], 'READY')
        for response in (self.op('arm'), self.go('no-permit')):
            self.assertEqual(self.code(response), 'saved_map_not_ready', response)
        self.assertIn('GATE_PERMIT_UNAVAILABLE', self.f.motion_map_block('R'))
        self.assertEqual(self.rows('missions'), [])
        self.assertEqual(self.op('disarm')[0], 202)


class Refusals(Approval):
    def test_only_admin_and_no_direct_verify(self):
        evaluation = self.evaluate()
        for who in ('operator', 'rmf', 'nobody'):
            for action, body in (('evaluations', fx.evaluation_body()), ('approve', fx.approval_body(evaluation['evaluation_id'])),
                                 ('revoke', {'reason': 'x'}), ('quarantine', {'reason': 'x'}), ('quarantine/clear', {'reason': 'x'})):
                self.assertIn(self.post(action, body, who)[0], (401, 403), (who, action))
        self.assertEqual(self.post('verify', {'status': 'VERIFIED', 'evidence': {'method': 'x'}})[0], 404)
        self.assertEqual(self.status_view()['verification_status'], 'UNVERIFIED')

    def test_bad_identifiers_and_paths_are_refused(self):
        self.assertIn('#', self.mvid)                                         # 실제 ID 형식(정상 흐름은 NormalFlow)
        for raw in ('%2E%2E%2Fx', 'a%2Fb', 'a%5Cb', 'bad%20id', '%00',
                    urllib.parse.quote(urllib.parse.quote(self.mvid, safe=''), safe='')):      # 두 번 인코딩은 풀리지 않는다
            status, body = self.request('POST', BASE + raw + '/evaluations', body=fx.evaluation_body())
            self.assertIn(status, (400, 403), (raw, body))
        self.assertEqual(self.code(self.post('evaluations', fx.evaluation_body(), mvid='nope#000000000000')), 'unknown_map_version')
        self.assertEqual(self.request('POST', BASE + 'x/y/evaluations', body={})[0], 404)
        self.assertEqual(self.reg.q("SELECT name FROM sqlite_master WHERE name='map_approval_evaluations'")[0]['name'], 'map_approval_evaluations')
        self.assertEqual(self.reg.one('SELECT COUNT(*) AS n FROM map_approval_evaluations WHERE map_version_id=?', (self.mvid,))['n'], 0)

    def test_client_verdicts_scores_and_bad_values_are_refused(self):
        for extra in ({'verdict': 'PASS'}, {'status': 'VERIFIED'}, {'score': 1.0}):
            self.assertEqual(self.code(self.post('evaluations', fx.evaluation_body(**extra))), 'unknown_field', extra)
        self.assertEqual(self.code(self.post('evaluations', fx.evaluation_body(items=[fx.item(measurements=[1])]))), 'unknown_field')
        response = self.request('POST', self.url('evaluations'), raw=b'{"policy_id": NaN}')
        self.assertEqual(self.code(response), 'bad_json')
        self.assertEqual(self.code(self.post('approve', dict(fx.approval_body('ev_missing')))), 'unknown_evaluation')

    def test_missing_dependent_or_altered_evidence_never_passes(self):
        cases = (([], 'INCONCLUSIVE'), ([fx.item(used_for_mapping=True)], 'INCONCLUSIVE'), ([fx.item(sha256='0' * 64)], 'FAIL'))
        for items, verdict in cases:
            self.assertEqual(self.evaluate(items=items)['verdict'], verdict, items)
        self.assertEqual(self.evaluate(scope='REAL_SITE')['verdict'], 'INCONCLUSIVE')
        broken = NS(policy_id=fx.POLICY.policy_id, sha256=fx.POLICY.sha256, evaluate=lambda *a: 1 / 0)
        fx.enable(self.reg, broken)
        self.assertEqual(self.evaluate()['verdict'], 'INCONCLUSIVE')

    def test_old_pass_cannot_be_approved_after_newer_result_or_policy_change(self):
        first = self.evaluate()
        self.evaluate(items=[])
        self.assertEqual(self.code(self.approve(first)), 'evaluation_superseded')
        second = self.evaluate()
        fx.enable(self.reg, NS(policy_id=fx.POLICY.policy_id, sha256='f' * 64, evaluate=fx.POLICY.evaluate))
        self.assertEqual(self.code(self.approve(second)), 'policy_changed')

    def test_policy_change_after_approval_closes_the_map(self):
        self.approved()
        fx.enable(self.reg, NS(policy_id=fx.POLICY.policy_id, sha256='f' * 64, evaluate=fx.POLICY.evaluate))
        self.assertEqual(self.status_view()['approval_problem'], 'POLICY_NOT_ACTIVE')
        self.assertEqual(self.code(self.select()), 'map_not_verified')

    def test_request_replay_does_not_create_or_revive(self):
        body = fx.evaluation_body()
        first, second = self.post('evaluations', body)[1], self.post('evaluations', body)[1]
        self.assertEqual((first['evaluation_id'], second['replay']), (second['evaluation_id'], True))
        self.assertEqual(self.code(self.post('evaluations', dict(body, items=[]))), 'request_id_conflict')
        approval = fx.approval_body(first['evaluation_id'])
        self.assertEqual(self.post('approve', approval)[0], 200)
        self.assertEqual(self.post('revoke', {'reason': 'unit'})[0], 200)
        replay = self.post('approve', approval)[1]
        self.assertEqual((replay['replay'], replay['current_problem']), (True, 'NOT_VERIFIED'))
        self.assertEqual(self.code(self.select()), 'map_not_verified')
        self.assertEqual(self.code(self.post('approve', fx.approval_body(first['evaluation_id']))), 'already_reviewed')

    def test_records_are_append_only(self):
        self.approved()
        for table in map_approval.TABLES:
            with self.assertRaises(Exception):
                self.reg.x(f'DELETE FROM {table}')


class Invalidation(Approval):
    def drive(self):
        self.approved(); self.assertEqual(self.select()[0], 202); self.apply()
        status, view = self.go('run')
        self.assertEqual(status, 201, view)
        command = [c for c in self.report()['commands'] if c['type'] == 'navigate_to_pose'][0]
        self.ack(command['command_id'], 'ACCEPTED'); self.ack(command['command_id'], 'EXECUTING')
        return view['mission_id']

    def test_revoke_while_driving_cancels_and_requests_disarm(self):
        self.drive()
        self.assertEqual(self.post('revoke', {'reason': 'unit'})[0], 200)
        commands = self.report()['commands']
        self.assertEqual([c['type'] for c in commands if c['type'] == 'cancel_mission'], ['cancel_mission'])
        self.assertTrue([c for c in self.rows('commands', "type='distributed_op'") if '"disarm"' in c['payload_json']])

    def test_quarantine_clear_does_not_restore_the_approval(self):
        evaluation = self.approved()
        self.assertEqual(self.post('quarantine', {'reason': 'unit'})[0], 200)
        self.assertEqual(self.code(self.select()), 'map_quarantined')
        self.assertEqual(self.post('quarantine/clear', {'reason': 'unit'})[0], 200)
        view = self.status_view()
        self.assertEqual((view['quarantine'], view['approval'], view['approval_problem']), ('CLEAR', 'NOT_APPROVED', 'NO_CURRENT_APPROVAL'))
        self.assertEqual(self.code(self.select()), 'map_not_verified')
        self.assertEqual(self.code(self.approve(evaluation)), 'already_reviewed')
        self.approved()                                                      # 새 평가와 검토로만 다시 열린다
        self.assertEqual(self.select()[0], 202)

    def test_evaluation_made_before_quarantine_cannot_be_approved(self):
        evaluation = self.evaluate()
        self.post('quarantine', {'reason': 'unit'}); self.post('quarantine/clear', {'reason': 'unit'})
        self.assertEqual(self.code(self.approve(evaluation)), 'new_evaluation_required')


class LegacyPremise(unittest.TestCase):
    """옛 안전 시험의 합성 전제가 제품 검사를 끄지 않는지 확인한다(단일 구성)."""

    def setUp(self):
        self.t = legacy.Tests('test_old_agent_blocked'); self.t.setUp(); self.addCleanup(self.t.tearDown)
        self.f = self.t.f

    def reason(self):
        self.f.robots['r']['state_ts'] = time.time()
        self.assertIsNone(self.f.safety_context('r'))
        return self.f.safety_context_reasons['r']['reason']

    def test_control_then_real_environment_no_proof_and_no_registry_are_refused(self):
        self.f.robots['r']['state_ts'] = time.time()
        self.assertIsNotNone(self.f.safety_context('r'))                      # 대조
        del self.f.single_config_is_real
        self.assertEqual(self.reason(), 'MAP_VERIFICATION_NOT_REAL_SITE')
        self.f.single_config_is_real = lambda robot: False
        reg = self.f.map_registry
        keep, reg.approval_policies = reg.approval_policies, {}
        self.addCleanup(setattr, reg, 'approval_policies', keep)
        self.assertEqual(self.reason(), 'MAP_VERIFICATION_UNPROVEN')
        self.f.map_registry = None
        self.assertEqual(self.reason(), 'MAP_REGISTRY_REQUIRED')


if __name__ == '__main__':
    unittest.main()
