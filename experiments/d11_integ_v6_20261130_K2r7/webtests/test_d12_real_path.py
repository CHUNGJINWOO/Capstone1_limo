"""[D12] 안내 최소 승인 경로: 현장 평가 → 검토 승인 → 실차 환경의 선택·적용 → 게이트 허가가 실린 arm → 방문객 안내, 그리고 주요 거부.
실제 HTTP 처리기·Fleet·SQLite·Map Registry와 제품 평가 정책. Central·Agent·게이트 보고는 모의(게이트의 허가 판정은 게이트 시험 담당).
"""
import base64
import copy
import hashlib
import json
import unittest
import uuid

import test_d5_v2_map as saved
import test_d8_map_approval as approval
import test_phase5_guide as baseline
from fleet_server import map_approval, real_site_policy

REAL = {'profile': 'real_drive', 'drive_allowed_by_profile': True, 'required': [], 'evidence': {}}


def measurement(floor, **over):
    doc = {'v': 1, 'robot_id': 'R', 'floor_id': floor,
           'distance_checks': [{'map_a': [-1.9, -1.9], 'map_b': [1.9, 1.9], 'tape_m': 5.40},
                               {'map_a': [-1.5, 0.0], 'map_b': [1.5, 0.0], 'tape_m': 3.02},
                               {'map_a': [0.0, -1.5], 'map_b': [0.0, 1.5], 'tape_m': 2.95}],
           'localization_checks': [{'reference': {'x': x, 'y': y, 'yaw_deg': 90}, 'estimate': {'x': x + 0.1, 'y': y - 0.1, 'yaw_deg': 96}}
                                   for x, y in ((-1.5, -1.5), (1.5, -1.5), (0.0, 1.0))]}
    doc.update(over)
    return doc


class RealPath(approval.Approval):
    def setUp(self):
        super().setUp()
        del self.f.gate_map_permit_problem                      # 시험 바탕의 허가 가정을 빼고 제품 판정을 쓴다
        self.floor = self.reg.get_map_version(self.mvid)['floor_id']
        self.gate.update(armed=False, arm_id=None, safety_profile=REAL, map_permit_api=1, map_permit=None)
        self.report()

    def site(self, doc=None, used=False):
        raw = json.dumps(doc or measurement(self.floor)).encode()
        status, body = self.post('evaluations', {'policy_id': real_site_policy.POLICY_ID, 'scope': 'REAL_SITE', 'request_id': uuid.uuid4().hex,
                                                 'items': [{'kind': real_site_policy.KIND, 'sha256': hashlib.sha256(raw).hexdigest(),
                                                            'data_b64': base64.b64encode(raw).decode(), 'used_for_mapping': used}]})
        self.assertEqual(status, 201, body)
        return body

    def approve_site(self, doc=None):
        evaluation = self.site(doc)
        self.assertEqual(evaluation['verdict'], 'PASS', evaluation)
        status, body = self.approve(evaluation)
        self.assertEqual((status, body.get('current_problem')), (200, None), body)

    def load(self):
        self.approve_site()
        self.assertEqual(self.select()[0], 202)
        self.apply()
        self.assertEqual(self.view()['state'], 'READY', self.view())

    def arm_payload(self):
        status, body = self.op('arm')
        self.assertEqual(status, 202, body)
        row = self.rows('commands', "command_id='%s'" % body['command_id'])[0]
        return json.loads(row['payload_json'])

    def armed(self, permit):
        self.gate.update(armed=True, arm_id='arm-1', map_permit=copy.deepcopy(permit)); self.report()

    def visit(self):
        self.f.cfg.distributed_visitor_guide = True
        self.addCleanup(setattr, self.f.cfg, 'distributed_visitor_guide', False)
        dest = self.f.upsert_destination(baseline.ADMIN, {'name': 'desk', 'map_version_id': self.mvid, 'x': 0.0, 'y': 0.0})
        self.f.set_guide_service(baseline.ADMIN, {'robot_id': 'R', 'enabled': True})
        link = self.f.create_visitor_link(baseline.ADMIN, {'label': 'qr', 'ttl_s': 3600})
        visitor = self.f.visitor_auth('Visitor ' + link['token'], 'v' * 20)
        return self.f.create_guide_request(visitor, {'destination_id': dest['destination_id']})


class NormalFlow(RealPath):
    def test_site_approval_permit_arm_and_visitor_guide(self):
        self.assertEqual(self.code(self.select()), 'map_not_verified')
        self.load()
        view = self.status_view()
        self.assertEqual((view['approval'], view['approved_robot_id'], view['drivable']), ('APPROVED_REAL_SITE', 'R', False))
        payload = self.arm_payload()
        permit = self.f.map_permit_for('R')
        self.assertEqual(payload['map_permit'], permit)
        self.assertEqual(sorted(permit), ['identity_sha256', 'map_id', 'map_version', 'map_version_id', 'v'])
        self.assertEqual([c['payload']['map_permit'] for c in self.report()['commands'] if c['type'] == 'distributed_op'], [permit])
        self.armed(permit)
        self.assertIsNone(self.f.motion_map_block('R'))
        request = self.visit()
        self.assertEqual(request['status'], 'ACCEPTED', request)
        self.report()
        self.assertEqual(len(self.rows('commands', "type='navigate_to_pose'")), 1)


class Refusals(RealPath):
    def test_measurements_below_criteria_are_not_approved_and_reasons_are_kept(self):
        few = measurement(self.floor); few['distance_checks'] = few['distance_checks'][:2]
        out = self.site(few)
        self.assertEqual(out['verdict'], 'INCONCLUSIVE'); self.assertIn('DISTANCE_CHECKS 2<3', ' '.join(out['reasons']))
        self.assertEqual(self.code(self.approve(out)), 'evaluation_not_passed')
        repeated = measurement(self.floor); repeated['distance_checks'] = [repeated['distance_checks'][0]] * 3
        self.assertEqual(self.site(repeated)['verdict'], 'INCONCLUSIVE')
        bad = measurement(self.floor); bad['distance_checks'][1]['tape_m'] = 3.2
        bad['localization_checks'][2]['estimate'] = {'x': 0.25, 'y': 1.0, 'yaw_deg': 101.5}
        out = self.site(bad)
        text = ' '.join(out['reasons'])
        self.assertEqual(out['verdict'], 'FAIL')
        for word in ('DIST2_ERROR', 'LOC3_POSITION_ERROR', 'LOC3_YAW_ERROR'):
            self.assertIn(word, text)
        self.assertEqual(self.status_view()['latest_evaluation']['reasons'], out['reasons'])
        self.assertEqual(self.site(measurement('other'))['verdict'], 'FAIL')
        self.assertEqual(self.site(used=True)['reasons'], ['NO_INDEPENDENT_EVIDENCE'])
        self.assertEqual(self.site({'v': 1})['verdict'], 'INCONCLUSIVE')
        self.assertEqual(self.code(self.select()), 'map_not_verified')

    def test_simulation_proof_and_synthetic_policy_never_open_the_real_robot(self):
        fx = approval.fx
        fx.prove(self.reg, self.mvid)
        self.assertIsNotNone(self.f.map_proof_problem(self.mvid, 'REAL_SITE', 'R'))
        self.assertEqual(self.code(self.select()), 'map_verification_not_real_site')
        synthetic = self.evaluate(scope='REAL_SITE')
        self.assertEqual((synthetic['verdict'], synthetic['reasons']), ('INCONCLUSIVE', ['REAL_SITE_NOT_SUPPORTED']))

    def test_approval_of_another_robot_or_for_simulation(self):
        self.approve_site(measurement(self.floor, robot_id='other'))
        self.assertEqual(self.f.map_proof_problem(self.mvid, 'REAL_SITE', 'R'), 'ROBOT_MISMATCH')
        self.assertEqual(self.select()[0] >= 400, True)
        self.assertEqual(self.f.map_proof_problem(self.mvid), 'SCOPE_MISMATCH')           # 현장 승인은 시뮬레이션 근거가 아니다

    def test_gate_without_permit_support_or_with_other_permit_stays_closed(self):
        self.load()
        self.gate.pop('map_permit_api'); self.report()
        self.assertEqual(self.code(self.op('arm')), 'saved_map_not_ready')
        self.assertIn('GATE_PERMIT_UNAVAILABLE', self.f.motion_map_block('R'))
        self.gate['map_permit_api'] = 1; self.report()
        permit = self.f.map_permit_for('R')
        for wrong in (None, dict(permit, identity_sha256='0' * 64), dict(permit, map_version='x')):
            self.armed(wrong)
            self.assertEqual(self.f.motion_map_block('R'), 'SAVED_MAP_GATE_PERMIT_MISMATCH', wrong)
            self.assertEqual(self.code(self.go('m-%s' % uuid.uuid4().hex[:6])), 'saved_map_not_ready')
        self.assertEqual(self.visit()['status'], 'UNAVAILABLE')
        self.assertEqual(self.rows('missions'), [])

    def test_client_permit_ignored_and_changed_selection_not_delivered(self):
        self.load()
        status, body = self.op('arm', map_permit={'v': 1, 'map_version_id': 'evil'})
        self.assertEqual(status, 202, body)
        row = self.rows('commands', "command_id='%s'" % body['command_id'])[0]
        payload = json.loads(row['payload_json'])
        self.assertEqual(payload['map_permit'], self.f.map_permit_for('R'))
        self.assertIsNone(self.f.distributed_op_block('R', payload))
        self.assertEqual(self.select(action='clear')[0], 202)
        self.assertEqual(self.f.distributed_op_block('R', payload), 'MAP_PERMIT_CHANGED')

    def test_map_content_change_after_arm_closes_motion(self):
        self.load(); self.armed(self.f.map_permit_for('R'))
        self.assertIsNone(self.f.motion_map_block('R'))
        self.apply(cells=bytes(128 for _ in self.cells))
        self.assertIsNotNone(self.f.motion_map_block('R'))

    def test_live_map_arm_carries_no_permit(self):
        self.assertNotIn('map_permit', self.arm_payload())


if __name__ == '__main__':
    unittest.main()
