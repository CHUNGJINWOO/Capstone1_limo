"""[D8 지도 승인 M1·M2] 저장 지도가 '지금도 근거 있는 VERIFIED'인지 판정하고, 서버가 계산한 평가만 승인한다.

원칙(설계 v1, 2026-11-30):
* 상태 글자 'VERIFIED'만으로는 주행에 쓰지 않는다. 이 모듈의 평가·검토 기록과 최신 검증 이력, 지금의 지도 신원, 지금 켜진 정책이
  모두 맞아야 한다. 근거 없는 기존 VERIFIED, DB의 상태만 바꾼 지도, 다른 경로로 쓴 VERIFIED는 모두 근거 없음이다.
* 판정은 서버가 한다. 클라이언트의 PASS·점수·측정값은 받지 않는다(원자료만 받는다).
* 제품의 평가 정책은 현장(REAL_SITE) 정책 하나뿐이다(real_site_policy.py, 코드 상수). 설정값·환경변수·API로 넣거나 바꿀 수 없다.
  시험은 시험 파일 안에서만 Registry 객체의 approval_policies에 합성 정책을 넣으며, 합성 정책은 SIMULATION 범위에만 효력이 있다.
* 실차(REAL_SITE) 근거는 제품 정책의 평가·검토이고, 측정 파일에 적은 robot_id의 로봇에만 효력이 있다.
* 폐기·격리·격리 해제는 검증 이력에 남으므로 그 앞의 승인은 더 이상 유효하지 않다(새 평가와 검토가 필요하다).

한계: 같은 DB·파일에 쓸 수 있는 주체의 위조는 해시와 이력만으로 막지 못한다. 게이트는 이 판정을 다시 확인하지 않는다.
"""
from __future__ import annotations

import base64
import binascii
import hashlib
import json
import math
import time
import uuid

from . import real_site_policy

SIMULATION, REAL_SITE = 'SIMULATION', 'REAL_SITE'
SCOPES = (SIMULATION, REAL_SITE)
VERDICTS = ('PASS', 'FAIL', 'INCONCLUSIVE')
MAX_ITEMS = 32
MAX_EVIDENCE_BYTES = 1024 * 1024                     # 원자료 합계. 이보다 큰 자료를 평가하는 방법은 아직 없다
IDENTITY_FIELDS = ('floor_id', 'content_sha256', 'yaml_sha256', 'pgm_sha256', 'width', 'height', 'resolution', 'origin_x', 'origin_y',
                   'origin_yaw', 'frame_id', 'negate', 'occupied_thresh', 'free_thresh')
EVALUATION_KEYS = {'policy_id', 'scope', 'items', 'request_id'}
ITEM_KEYS = {'kind', 'sha256', 'data_b64', 'used_for_mapping', 'collected', 'produced_by'}
APPROVE_KEYS = {'evaluation_id', 'reason', 'request_id'}

SCHEMA = """
CREATE TABLE IF NOT EXISTS map_approval_evaluations (
    seq INTEGER PRIMARY KEY AUTOINCREMENT,
    evaluation_id TEXT NOT NULL UNIQUE,
    ts REAL NOT NULL,
    map_version_id TEXT NOT NULL REFERENCES map_versions(map_version_id) ON DELETE RESTRICT,
    scope TEXT NOT NULL,
    policy_id TEXT NOT NULL,
    policy_sha256 TEXT NOT NULL,
    identity_json TEXT NOT NULL,
    history_seq INTEGER NOT NULL,
    bundle_json TEXT NOT NULL,
    verdict TEXT NOT NULL,
    reasons_json TEXT NOT NULL,
    requested_by TEXT NOT NULL,
    request_id TEXT NOT NULL,
    request_sha256 TEXT NOT NULL,
    UNIQUE (requested_by, request_id)
);
CREATE TABLE IF NOT EXISTS map_approval_reviews (
    evaluation_id TEXT PRIMARY KEY REFERENCES map_approval_evaluations(evaluation_id) ON DELETE RESTRICT,
    ts REAL NOT NULL,
    reviewed_by TEXT NOT NULL,
    reason TEXT NOT NULL,
    request_id TEXT NOT NULL,
    UNIQUE (reviewed_by, request_id)
);
"""
TABLES = ('map_approval_evaluations', 'map_approval_reviews')


class ApprovalError(Exception):
    def __init__(self, status, code, message):
        super().__init__(message)
        self.status, self.code, self.message = status, code, message


def ensure_schema(reg):
    """쓰기 경로에서만 부른다. 조회는 DB를 바꾸지 않는다(표가 없으면 근거 없음)."""
    with reg.lock:
        for statement in SCHEMA.split(';'):
            if statement.strip():
                reg.x(statement)
        for table in TABLES:
            for verb in ('UPDATE', 'DELETE'):
                reg.x(f'CREATE TRIGGER IF NOT EXISTS trg_{table}_no_{verb.lower()} BEFORE {verb} ON {table} '
                      f"BEGIN SELECT RAISE(ABORT, '{table} is append-only'); END")


BUILTIN_POLICIES = {real_site_policy.POLICY_ID: real_site_policy.POLICY}


def active_policies(reg):
    """지금 켜진 정책. 제품 정책은 항상 있고 같은 이름으로 덮어쓸 수 없다. approval_policies는 시험 파일만 넣는다."""
    return {**(getattr(reg, 'approval_policies', None) or {}), **BUILTIN_POLICIES}


def active_policy(reg, policy_id):
    return active_policies(reg).get(policy_id)


def policy_scopes(policy):
    """REAL_SITE는 제품 정책 객체 하나만. 그 밖(시험 합성 정책)은 SIMULATION만."""
    return (REAL_SITE,) if policy is real_site_policy.POLICY else (SIMULATION,)


def _evidence_robot(evaluation):
    """승인한 측정 파일에 적힌 robot_id(없거나 둘 이상이면 None)."""
    files = [i for i in json.loads(evaluation['bundle_json']) if i.get('kind') == real_site_policy.KIND and i.get('used_for_mapping') is False]
    if len(files) != 1:
        return None
    return real_site_policy.parse(base64.b64decode(files[0]['data_b64']))['robot_id']


def identity_of(row):
    return {k: row[k] for k in IDENTITY_FIELDS}


def _history_seq(reg, mvid):
    row = reg.one('SELECT MAX(seq) AS s FROM map_verification_history WHERE map_version_id=?', (mvid,))
    return int(row['s'] or 0)


def _quarantined(reg, mvid):
    q = reg.one('SELECT status FROM map_quarantines WHERE map_version_id=?', (mvid,))
    return bool(q) and str(q.get('status', '')).upper() in ('ACTIVE', 'QUARANTINED')


def proof_problem(reg, mvid, scope=None, robot_id=None):
    """None이면 지금 유효한 승인 근거가 있다. 아니면 사유. 확인할 수 없으면 사유를 돌려준다(통과 아님).

    scope를 주지 않으면 SIMULATION으로 본다(현장 근거는 범위와 로봇을 밝혀 물어야 한다).
    파일 무결성과 격리는 호출하는 쪽이 따로 확인한다(여기서는 승인 근거만 본다)."""
    scope = scope or SIMULATION
    if scope not in SCOPES:
        return 'SCOPE_MISMATCH'
    if scope == REAL_SITE and not robot_id:
        return 'ROBOT_ID_REQUIRED'
    return _current_approval(reg, mvid, scope, robot_id)[0]


def real_site_approval(reg, mvid):
    """(사유 또는 None, 승인된 robot_id). 로봇과 무관한 표시·목록용. 주행 판정은 proof_problem(..., robot_id)."""
    return _current_approval(reg, mvid, REAL_SITE, None)


def _current_approval(reg, mvid, scope, robot_id):
    try:
        row = reg.one('SELECT * FROM map_versions WHERE map_version_id=?', (mvid,))
        if row is None or row['verification_status'] != 'VERIFIED':
            return 'NOT_VERIFIED', None
        last = reg.one('SELECT to_status, evidence_json FROM map_verification_history WHERE map_version_id=? ORDER BY seq DESC LIMIT 1', (mvid,))
        if not last or last['to_status'] != 'VERIFIED' or last['evidence_json'] != row['verification_evidence_json']:
            return 'NO_CURRENT_APPROVAL', None
        evaluation_id = json.loads(last['evidence_json']).get('evaluation_id')
        if not isinstance(evaluation_id, str) or reg.one(
                "SELECT 1 AS x FROM sqlite_master WHERE type='table' AND name=?", (TABLES[0],)) is None:
            return 'NO_SERVER_EVALUATION', None
        e = reg.one('SELECT * FROM map_approval_evaluations WHERE evaluation_id=?', (evaluation_id,))
        review = reg.one('SELECT 1 AS x FROM map_approval_reviews WHERE evaluation_id=?', (evaluation_id,))
        if e is None or review is None or e['verdict'] != 'PASS' or e['map_version_id'] != mvid:
            return 'NO_SERVER_EVALUATION', None
        policy = active_policy(reg, e['policy_id'])
        if policy is None or policy.sha256 != e['policy_sha256']:
            return 'POLICY_NOT_ACTIVE', None
        if json.loads(e['identity_json']) != identity_of(row):
            return 'IDENTITY_MISMATCH', None
        if e['scope'] != scope or e['scope'] not in policy_scopes(policy):
            return 'SCOPE_MISMATCH', None
        approved_robot = None
        if scope == REAL_SITE:
            approved_robot = _evidence_robot(e)
            if approved_robot is None or (robot_id is not None and approved_robot != robot_id):
                return 'ROBOT_MISMATCH', approved_robot
    except Exception:                                    # noqa: BLE001
        return 'APPROVAL_LOOKUP_FAILED', None
    return None, approved_robot
    return None


def _text(value, name, limit=128):
    if not isinstance(value, str) or not value.strip() or len(value) > limit:
        raise ApprovalError(400, 'bad_request', f'{name}: non-empty string up to {limit} characters required')
    return value


def _require_keys(body, allowed):
    if not isinstance(body, dict) or set(body) - allowed:
        extra = sorted(set(body) - allowed) if isinstance(body, dict) else []
        raise ApprovalError(400, 'unknown_field', 'only %s are accepted (verdicts, scores and status are computed by the server); got %s'
                            % (sorted(allowed), extra))


def _items(raw):
    if not isinstance(raw, list) or len(raw) > MAX_ITEMS:
        raise ApprovalError(400, 'bad_request', f'items: list of up to {MAX_ITEMS} entries')
    out, total = [], 0
    for item in raw:
        _require_keys(item, ITEM_KEYS)
        kind, claimed = _text(item.get('kind'), 'kind', 64), _text(item.get('sha256'), 'sha256', 64)
        if type(item.get('used_for_mapping')) is not bool:
            raise ApprovalError(400, 'bad_request', 'used_for_mapping: boolean required')
        try:
            data = base64.b64decode(_text(item.get('data_b64'), 'data_b64', 2 * MAX_EVIDENCE_BYTES), validate=True)
        except (binascii.Error, ValueError):
            raise ApprovalError(400, 'bad_request', 'data_b64: invalid base64')
        total += len(data)
        if total > MAX_EVIDENCE_BYTES:
            raise ApprovalError(413, 'evidence_too_large', f'raw evidence exceeds {MAX_EVIDENCE_BYTES} bytes')
        out.append({'kind': kind, 'sha256': claimed, 'data': data, 'used_for_mapping': item['used_for_mapping'],
                    'collected': str(item.get('collected', ''))[:64], 'produced_by': str(item.get('produced_by', ''))[:64]})
    return out


def _evaluation_view(e):
    return {'evaluation_id': e['evaluation_id'], 'ts': e['ts'], 'map_version_id': e['map_version_id'], 'scope': e['scope'],
            'policy_id': e['policy_id'], 'policy_sha256': e['policy_sha256'], 'verdict': e['verdict'],
            'reasons': json.loads(e['reasons_json']), 'requested_by': e['requested_by']}


def request_evaluation(reg, mvid, actor, body):
    """원자료를 받아 서버가 판정을 계산하고 남긴다. 통과해도 아직 주행할 수 없다(검토 승인 필요)."""
    _require_keys(body, EVALUATION_KEYS)
    request_id, policy_id = _text(body.get('request_id'), 'request_id'), _text(body.get('policy_id'), 'policy_id', 64)
    scope = body.get('scope')
    if scope not in SCOPES:
        raise ApprovalError(400, 'bad_request', 'scope must be SIMULATION or REAL_SITE')
    items = _items(body.get('items'))
    digest = hashlib.sha256(json.dumps([mvid, body], sort_keys=True).encode()).hexdigest()
    ensure_schema(reg)
    with reg.transaction():
        old = reg.one('SELECT * FROM map_approval_evaluations WHERE requested_by=? AND request_id=?', (actor, request_id))
        if old:
            if old['request_sha256'] != digest:
                raise ApprovalError(409, 'request_id_conflict', 'request_id already used with a different request')
            return dict(_evaluation_view(old), replay=True)
        row = reg.one('SELECT * FROM map_versions WHERE map_version_id=?', (mvid,))
        if row is None:
            raise ApprovalError(404, 'unknown_map_version', 'no such map version')
        identity = identity_of(row)
        policy = active_policy(reg, policy_id)
        independent = [i for i in items if not i['used_for_mapping']]
        if reg.verify_bundle_integrity(mvid).get('ok') is not True:
            verdict, reasons = 'FAIL', ['MAP_INTEGRITY_FAILED']
        elif _quarantined(reg, mvid):
            verdict, reasons = 'FAIL', ['MAP_QUARANTINED']
        elif any(hashlib.sha256(i['data']).hexdigest() != i['sha256'] for i in items):
            verdict, reasons = 'FAIL', ['EVIDENCE_HASH_MISMATCH']
        elif policy is None:
            verdict, reasons = 'INCONCLUSIVE', ['NO_ACTIVE_POLICY']
        elif scope not in policy_scopes(policy):
            verdict, reasons = 'INCONCLUSIVE', ['REAL_SITE_NOT_SUPPORTED' if scope == REAL_SITE else 'SCOPE_NOT_SUPPORTED_BY_POLICY']
        elif not independent:
            verdict, reasons = 'INCONCLUSIVE', ['NO_INDEPENDENT_EVIDENCE']
        else:
            try:
                verdict, reasons = policy.evaluate(dict(identity), scope, [dict(i) for i in independent])
                reasons = [str(r)[:160] for r in reasons][:20]
                if verdict not in VERDICTS:
                    verdict, reasons = 'INCONCLUSIVE', ['EVALUATOR_UNKNOWN_VERDICT']
            except Exception as exc:                     # noqa: BLE001 — 평가 실패는 통과가 아니다
                verdict, reasons = 'INCONCLUSIVE', ['EVALUATOR_ERROR:%s' % type(exc).__name__]
        stored = [dict({k: v for k, v in i.items() if k != 'data'}, data_b64=base64.b64encode(i['data']).decode('ascii')) for i in items]
        eid = 'ev_' + uuid.uuid4().hex[:16]
        reg.x('INSERT INTO map_approval_evaluations(evaluation_id, ts, map_version_id, scope, policy_id, policy_sha256, identity_json, '
              'history_seq, bundle_json, verdict, reasons_json, requested_by, request_id, request_sha256) VALUES(?,?,?,?,?,?,?,?,?,?,?,?,?,?)',
              (eid, time.time(), mvid, scope, policy_id, policy.sha256 if policy else '', json.dumps(identity, sort_keys=True),
               _history_seq(reg, mvid), json.dumps(stored, sort_keys=True), verdict, json.dumps(reasons), actor, request_id, digest))
        reg._audit(actor, 'MAP_APPROVAL_EVALUATED', mvid, {'evaluation_id': eid, 'verdict': verdict, 'reasons': reasons})
        return dict(_evaluation_view(reg.one('SELECT * FROM map_approval_evaluations WHERE evaluation_id=?', (eid,))), replay=False)


def approve(reg, mvid, actor, body):
    """통과한 평가 하나를 검토 승인한다. 승인 직전에 지도 신원·무결성·격리·정책·이력을 다시 확인한다."""
    _require_keys(body, APPROVE_KEYS)
    request_id, evaluation_id = _text(body.get('request_id'), 'request_id'), _text(body.get('evaluation_id'), 'evaluation_id', 64)
    reason = _text(body.get('reason'), 'reason', 400)
    ensure_schema(reg)
    with reg.transaction():
        old = reg.one('SELECT * FROM map_approval_reviews WHERE reviewed_by=? AND request_id=?', (actor, request_id))
        if old:
            if (old['evaluation_id'], old['reason']) != (evaluation_id, reason):
                raise ApprovalError(409, 'request_id_conflict', 'request_id already used with a different request')
            scoped = reg.one('SELECT scope FROM map_approval_evaluations WHERE evaluation_id=?', (evaluation_id,))
            return {'approved': True, 'replay': True, 'evaluation_id': evaluation_id,
                    'current_problem': _current_approval(reg, mvid, scoped['scope'], None)[0]}   # 예전 응답의 재전송은 승인을 되살리지 않는다
        e = reg.one('SELECT * FROM map_approval_evaluations WHERE evaluation_id=?', (evaluation_id,))
        if e is None or e['map_version_id'] != mvid:
            raise ApprovalError(404, 'unknown_evaluation', 'no such evaluation for this map version')

        def refuse(code, message):
            raise ApprovalError(409, code, message)
        if e['verdict'] != 'PASS':
            refuse('evaluation_not_passed', 'only a server-computed PASS can be approved: ' + e['verdict'])
        if e['scope'] == REAL_SITE and e['policy_id'] != real_site_policy.POLICY_ID:
            refuse('real_site_not_supported', 'REAL_SITE approval needs the built-in site policy')
        newest = reg.one('SELECT evaluation_id FROM map_approval_evaluations WHERE map_version_id=? AND scope=? ORDER BY seq DESC LIMIT 1',
                         (mvid, e['scope']))
        if newest['evaluation_id'] != evaluation_id:
            refuse('evaluation_superseded', 'a newer evaluation exists for this map and scope')
        if reg.one('SELECT 1 AS x FROM map_approval_reviews WHERE evaluation_id=?', (evaluation_id,)):
            refuse('already_reviewed', 'this evaluation was already used for an approval')
        if _history_seq(reg, mvid) != e['history_seq']:
            refuse('new_evaluation_required', 'verification, revocation or quarantine history changed after this evaluation')
        row = reg.one('SELECT * FROM map_versions WHERE map_version_id=?', (mvid,))
        if row['source_mode'] == 'SLAM_LIVE_SNAPSHOT':
            refuse('live_snapshot', 'SLAM live snapshots can never be VERIFIED')
        if _quarantined(reg, mvid):
            refuse('map_quarantined', 'map version is quarantined')
        if reg.verify_bundle_integrity(mvid).get('ok') is not True:
            refuse('map_integrity_failed', 'bundle files differ from the registered hashes')
        if json.loads(e['identity_json']) != identity_of(row):
            refuse('identity_changed', 'map identity differs from the evaluated one')
        policy = active_policy(reg, e['policy_id'])
        if policy is None or policy.sha256 != e['policy_sha256']:
            refuse('policy_changed', 'the evaluated policy is not active with the same hash')
        if e['scope'] not in policy_scopes(policy):
            refuse('scope_not_allowed', 'the policy does not cover this scope')
        now = time.time()
        evidence = json.dumps({'method': 'server_evaluation', 'evaluation_id': evaluation_id, 'policy_id': e['policy_id'],
                               'policy_sha256': e['policy_sha256'], 'scope': e['scope'], 'reviewed_by': actor,
                               'reviewer_is_requester': actor == e['requested_by']}, sort_keys=True)
        reg.x('INSERT INTO map_approval_reviews(evaluation_id, ts, reviewed_by, reason, request_id) VALUES(?,?,?,?,?)',
              (evaluation_id, now, actor, reason, request_id))
        reg.x('UPDATE map_versions SET verification_status=?, verification_evidence_json=?, verified_by=?, verified_at=? WHERE map_version_id=?',
              ('VERIFIED', evidence, actor, now, mvid))
        reg.x('INSERT INTO map_verification_history(ts, map_version_id, from_status, to_status, actor, actor_role, reason, evidence_json, '
              'rmf_compatibility_json) VALUES(?,?,?,?,?,?,?,?,?)',
              (now, mvid, row['verification_status'], 'VERIFIED', actor, 'admin', reason, evidence, row['rmf_compatibility_json']))
        reg._audit(actor, 'MAP_VERSION_VERIFIED', mvid, {'evaluation_id': evaluation_id, 'reason': reason})
    return {'approved': True, 'replay': False, 'evaluation_id': evaluation_id, 'current_problem': _current_approval(reg, mvid, e['scope'], None)[0]}


def approval_view(reg, mvid):
    """화면·API용. 무결성, 격리, 상태 글자, 평가, 승인 근거를 따로 보여 주고 '주행 가능'은 만들지 않는다."""
    row = reg.one('SELECT * FROM map_versions WHERE map_version_id=?', (mvid,))
    if row is None:
        raise ApprovalError(404, 'unknown_map_version', 'no such map version')
    try:
        integrity = 'OK' if reg.verify_bundle_integrity(mvid).get('ok') is True else 'FAILED'
    except Exception:                                    # noqa: BLE001
        integrity = 'UNKNOWN'
    try:
        quarantine = 'ACTIVE' if _quarantined(reg, mvid) else 'CLEAR'
    except Exception:                                    # noqa: BLE001
        quarantine = 'UNKNOWN'
    latest = None
    if reg.one("SELECT 1 AS x FROM sqlite_master WHERE type='table' AND name=?", (TABLES[0],)):
        e = reg.one('SELECT * FROM map_approval_evaluations WHERE map_version_id=? ORDER BY seq DESC LIMIT 1', (mvid,))
        if e:
            latest = _evaluation_view(e)
            latest['reviewed'] = bool(reg.one('SELECT 1 AS x FROM map_approval_reviews WHERE evaluation_id=?', (e['evaluation_id'],)))
    problem = proof_problem(reg, mvid)
    real_problem, real_robot = real_site_approval(reg, mvid)
    approval = 'APPROVED_REAL_SITE' if real_problem is None else 'APPROVED_SIMULATION' if problem is None else 'NOT_APPROVED'
    # 주행 가능 여부는 로봇·게이트·arm·위치에 달려 있어 지도 화면에서는 만들지 않는다.
    return {'map_version_id': mvid, 'integrity': integrity, 'quarantine': quarantine, 'verification_status': row['verification_status'],
            'latest_evaluation': latest, 'approval': approval, 'approved_robot_id': real_robot if real_problem is None else None,
            'approval_problem': None if approval != 'NOT_APPROVED' else problem, 'active_policies': sorted(active_policies(reg)),
            'gate_check': 'PER_ARM', 'drivable': False, 'drivable_reason': 'REQUIRES_APPLY_LOCALIZATION_GATE_PERMIT_AND_ARM'}


def finite_json(text):
    """요청 본문: NaN·Infinity와 객체가 아닌 값을 거부한다."""
    def reject(value):
        raise ValueError('non-finite number ' + value)
    body = json.loads(text, parse_constant=reject, parse_float=lambda v: float(v) if math.isfinite(float(v)) else reject(v))
    if not isinstance(body, dict):
        raise ValueError('object required')
    return body
