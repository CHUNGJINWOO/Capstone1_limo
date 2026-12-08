"""D5 Central 목표 게이트 연결(Fleet 서버 쪽). `--central-goal-gate`를 켰을 때만 동작하고, 끄면 D4의 차단이 그대로다.

책임 분리: Fleet은 인증·역할·Lease·멱등 키·지도 참조 결속과 임무 기록을 맡는다. 목표의 지도·costmap·위치·센서·경로 판정과
Nav2 목표 소유·취소는 Central 목표 게이트, 이동 승인·정지의 최종 권위는 Edge Gate다. 서버의 판정은 화면 표시와 1차 거부일 뿐이다.
상태 근거: Robot Agent가 보고하는 state.distributed.central.goal_gate(게이트가 낸 상태를 옮긴 것). 보고가 오래되면 연결 없음으로 본다.
세대 결속: 임무는 접수 순간의 central_session·Edge boot/session/epoch·map_id/version·arm_id와 Lease에 묶이고, 하나라도 달라지면
전달하지 않는다. 전달된 임무의 Lease가 사라지면 취소 명령을 보낸다. 서버 재시작 시 이전 임무는 기존 규칙대로 무효화된다.
"""
import base64
import hashlib
import json
import math
import re
import time
import uuid

from .authority import REVOKE_PENDING, DriveAuthorityMixin
from .cancel_policy import NAV_OPEN, CancelPolicyMixin
from .distributed import runtime_view
from .map_apply import MapApplyMixin

IDENTITY = ('central_session', 'edge_boot', 'edge_session', 'edge_epoch', 'map_id', 'map_version', 'arm_id')
OPS = ('arm', 'disarm', 'mapping_start', 'mapping_pause', 'mapping_resume', 'mapping_stop', 'save', 'confirm_localization')
STOP_OPS = ('disarm', 'mapping_pause', 'mapping_stop')      # 정지 방향 요청: 중복·Lease 조건으로 막지 않는다
OPENING_MAPPING_OPS = ('mapping_start', 'mapping_resume')
# 구동 승인으로 이어지는 요청. 이전 이동의 결과를 모르면 받지 않고, 전달·재전송 직전에도 조건을 다시 본다.
OPENING_DRIVE_OPS = ('arm',) + OPENING_MAPPING_OPS
# 맵핑과 항법은 동시에 켜지지 않는다. 기존 규칙(맵핑 세션이 STOPPED가 되기 전에는 이동 차단)과 같게 게이트가 IDLE/STOPPED를
# 보고할 때만 임무를 연다. PAUSED·*_REQUESTED·값 없음은 모두 차단한다(모르면 차단).
MAPPING_QUIET = ('IDLE', 'STOPPED')
# MAP_INVALID: 지도 자체를 주행에 쓸 수 없다고 확인된 상태. 진행 임무를 취소하고, 승인(arm)이 남아 있으면 disarm도 요청한다.
MAP_INVALID_STATES = ('SELECTION_RECORD_INVALID', 'SELECTION_REQUIRED', 'REGISTRY_UNAVAILABLE', 'REGISTRY_MAP_INTEGRITY_FAILED',
                      'REGISTRY_MAP_QUARANTINED', 'REGISTRY_MAP_REVOKED', 'MAP_UNVERIFIED', 'REGISTRY_MAP_CHANGED',
                      'MAP_VERIFICATION_NOT_REAL_SITE', 'MAP_VERIFICATION_UNPROVEN', 'CONTENT_MISMATCH')
# 적용이 어긋난 상태는 진행 임무만 취소한다. 보고가 잠깐 없는 LIVE_MAP_UNCONFIRMED는 새 승인만 막는다(게이트가 자체 판정).
MAP_WRONG_STATES = MAP_INVALID_STATES + ('SELECTED_NOT_APPLIED', 'APPLIED_MODE_UNCONFIRMED')
SAVE_NAME_RE = re.compile(r'[A-Za-z0-9_-]{1,64}')
SAVE_FILE_LIMIT = 40 * 1024 * 1024     # 두 파일의 원본 크기 합. HTTP 본문 상한(MAX_MAPPING_BUNDLE)이 먼저 적용된다
OP_PENDING_WINDOW_S = 40.0      # 명령 TTL 10 s + Agent 증거 대기 25 s 보다 길게. 지나면 게이트 상태 보고가 기준이다.
UNFINISHED_MISSION = "('QUEUED','DISPATCHED','ACCEPTED','EXECUTING','CANCELING','RECONCILIATION_REQUIRED')"


def safety_profile_view(gate):
    """게이트가 보고한 안전 프로파일·항목별 증거를 크기 제한해 옮긴다. 형식이 다르면 None(화면에는 '미수신').

    서버는 증거를 만들거나 고치지 않는다. 판정 권위는 Central 게이트에 있다."""
    sp = gate.get('safety_profile') if isinstance(gate, dict) else None
    if not isinstance(sp, dict):
        return None
    required, evidence = sp.get('required'), sp.get('evidence')
    if not isinstance(sp.get('profile'), str) or not isinstance(required, list) or not isinstance(evidence, dict):
        return None
    return {'profile': sp['profile'][:32], 'drive_allowed_by_profile': sp.get('drive_allowed_by_profile') is True,
            'required': [str(x)[:32] for x in required[:12]],
            'evidence': {str(k)[:32]: str(v)[:160] for k, v in list(evidence.items())[:12]}}


def new_goal_block(gate):
    """새 목표 승인 기준을 지금 통과하지 못하는 필수 증거(없으면 None).

    왜: 게이트의 block_reasons는 arm 뒤에는 '주행 지속' 기준이라, STALL_PENDING처럼 승인은 유지되지만 새 목표는 거부되는 구간이
    화면에 '접수 가능'으로 보였다. 증거 항목(evidence)은 게이트가 승인 기준으로 계산한 값이므로 그대로 써서 서버가 더 엄격해지는
    방향으로만 막는다. 보고가 없으면 판단하지 않는다(게이트가 최종 거부한다)."""
    view = safety_profile_view(gate)
    if view is None:
        return None
    if not view['drive_allowed_by_profile']:
        return 'NEW_GOAL_PROFILE_NO_DRIVE:' + view['profile']
    for name in view['required']:
        code = view['evidence'].get(name, 'EVIDENCE_MISSING')
        if code != 'OK':
            return 'NEW_GOAL_EVIDENCE:%s:%s' % (name, code)
    return None


class DistributedGate(DriveAuthorityMixin, CancelPolicyMixin, MapApplyMixin):
    def gate_enabled(self):
        return bool(getattr(self.cfg, 'distributed_d4', False) and getattr(self.cfg, 'central_goal_gate', False))

    def distributed_view(self, r):
        """화면 표시용 투영. 게이트 연결이 켜지고 게이트가 준비 상태일 때만 motion_allowed를 참으로 보인다(실제 권위는 게이트·Edge)."""
        view = runtime_view(r)
        if self.gate_enabled():
            ctx, reasons = self.gate_context(r['robot_id'])
            central = ((r.get('state') or {}).get('distributed') or {}).get('central') or {}
            gate = central.get('goal_gate') if isinstance(central.get('goal_gate'), dict) else {}
            mapping = self.mapping_block(r['robot_id'])
            if mapping:
                reasons = reasons + [mapping]
            unresolved = self.unresolved_block(r['robot_id'])
            if unresolved:
                reasons = reasons + [unresolved]
            central_map = self.central_map_view(r['robot_id'])
            saved_map = self.saved_map_block(r['robot_id'])
            if saved_map:
                reasons = reasons + [saved_map]
            map_view = self.map_view_block(r['robot_id'], ctx) if ctx else 'MAP_VIEW_UNJUDGED'
            # new_goal_block은 motion_allowed에 넣지 않는다: motion_allowed는 RMF 어댑터가 진행 중 연결 판정에도 쓴다.
            view.update(safety_profile=safety_profile_view(gate) if view['central'] == 'ONLINE' else None,
                        new_goal_block=new_goal_block(gate) if view['central'] == 'ONLINE' else None)
            view.update(goal_gate_connected=True, motion_allowed=ctx is not None and not (mapping or unresolved or saved_map),
                        block_reasons=reasons, unresolved=unresolved, central_map=central_map,
                        map_view={'ok': map_view is None, 'reason': map_view},
                        operating_authority=self.drive_authority_view(r['robot_id']),
                        drive_authority=gate.get('drive_authority') is True,
                        goal_gate={k: gate.get(k) for k in ('state', 'armed', 'arm_id', 'mapping', 'active', 'last_reject', 'last_invalidation',
                                                            'map_permit_api', 'map_permit', 'clock_authority_api')})
        return view

    def gate_context(self, robot_id):
        """(결속 문맥 또는 None, 차단 사유 목록). 게이트가 보고한 사유를 그대로 전달한다(임의의 '정상' 보정 없음)."""
        r = self.robots.get(robot_id)
        if not r:
            return None, ['UNKNOWN_ROBOT']
        view = runtime_view(r)
        if view['central'] != 'ONLINE' or view['edge'] != 'ONLINE':
            return None, ['CENTRAL_%s' % view['central'], 'EDGE_%s' % view['edge']]
        central = ((r.get('state') or {}).get('distributed') or {}).get('central') or {}
        gate = central.get('goal_gate')
        if not isinstance(gate, dict):
            return None, ['GOAL_GATE_REPORT_MISSING']
        reasons = [str(x)[:160] for x in gate.get('block_reasons', []) if isinstance(x, str)][:12]
        if gate.get('armed') is not True or not isinstance(gate.get('arm_id'), str):
            reasons = reasons or ['NOT_ARMED']
        ctx = {'central_session': view['central_session'], 'edge_boot': view['edge_boot'], 'edge_session': view['edge_session'],
               'edge_epoch': view['edge_epoch'], 'map_id': view['map_id'], 'map_version': view['map_version'],
               'arm_id': gate.get('arm_id'), 'gate_state': gate.get('state')}
        missing = [k for k in IDENTITY if ctx.get(k) in (None, '')]
        if missing:
            reasons.append('GATE_CONTEXT_INCOMPLETE:' + ','.join(missing))
        return (None if reasons else ctx), reasons

    def pending_distributed_ops(self, robot_id):
        """아직 결과(종료 ACK)가 없는 최근 운영 요청의 op 이름 집합."""
        rows = self.db.q("SELECT payload_json FROM commands WHERE robot_id=? AND type='distributed_op' AND created_at>? "
                         "AND status NOT IN ('SUCCEEDED','FAILED','CANCELED','REJECTED','EXPIRED')",
                         (robot_id, time.time() - OP_PENDING_WINDOW_S))
        return {json.loads(row['payload_json']).get('op') for row in rows}

    def new_goal_evidence_block(self, robot_id):
        """새 임무 접수에만 쓰는 추가 차단. 정지 요청·취소·진행 중 임무의 지속 판정에는 쓰지 않는다."""
        central = (((self.robots.get(robot_id) or {}).get('state') or {}).get('distributed') or {}).get('central') or {}
        return new_goal_block(central.get('goal_gate'))

    def mapping_block(self, robot_id):
        """이동 임무를 막는 맵핑 사유(없으면 None). 게이트가 보고한 상태와 아직 반영 전인 시작·재개 요청을 함께 본다."""
        state = (self.robots.get(robot_id) or {}).get('state') or {}
        central = (state.get('distributed') or {}).get('central') or {}
        gate = central.get('goal_gate') if isinstance(central.get('goal_gate'), dict) else {}
        mapping = gate.get('mapping')
        if mapping == 'PAUSED':
            # 일시 정지는 맵핑 세션이 열린 채 멈춘 상태다. 작업 종료(STOPPED)와 구분해 알리되, V1에서는 이동을 계속 막는다.
            return 'MAPPING_PAUSED_SESSION_OPEN'
        if mapping not in MAPPING_QUIET:
            return 'MAPPING_ACTIVE:%s' % (str(mapping)[:40] if mapping else 'UNKNOWN')
        pending = sorted(self.pending_distributed_ops(robot_id) & set(OPENING_MAPPING_OPS))
        return 'MAPPING_REQUEST_PENDING:' + ','.join(pending) if pending else None

    def mapping_reported_active(self, robot_id):
        """게이트가 맵핑 진행 상태를 명시적으로 보고했을 때만 참(보고가 없다는 이유로는 진행 중 임무를 취소하지 않는다)."""
        block = self.mapping_block(robot_id) or ''
        return block == 'MAPPING_PAUSED_SESSION_OPEN' or (block.startswith('MAPPING_ACTIVE:') and not block.endswith(':UNKNOWN'))

    def map_view_block(self, robot_id, ctx):
        """웹이 그리는 지도 그림이 현재 Central 지도와 같은지 확인한다(None=일치 또는 그림 없음).

        지도 클릭 좌표는 그림 위에서 만들어지므로, 이전 지도의 그림에 현재 지도 이름을 붙여 보낸 목표는 받지 않는다."""
        row = self.db.one('SELECT map_png, map_meta_json FROM robots WHERE robot_id=?', (robot_id,))
        if not row or not row['map_png']:
            return None
        try:
            meta = json.loads(row['map_meta_json'] or '{}')
        except ValueError:
            return 'MAP_VIEW_META_INVALID'
        if meta.get('frame_id') != 'map':
            return 'MAP_VIEW_FRAME_NOT_MAP'
        if (meta.get('bound_map_id'), meta.get('bound_map_version')) != (ctx['map_id'], ctx['map_version']):
            return 'MAP_VIEW_STALE'
        return None

    def distributed_goal_precheck(self, robot_id, requester=None):
        """화면용 목표 사전 점검. 서버는 costmap을 보지 않으며, 좌표·경로의 최종 판정은 Central 게이트가 접수 때 한다."""
        ctx, reasons = self.gate_context(robot_id)
        reasons = list(reasons)
        if ctx:
            if ctx['gate_state'] != 'IDLE':
                reasons.append('CENTRAL_GOAL_BUSY:%s' % ctx['gate_state'])
            view = self.map_view_block(robot_id, ctx)
            if view:
                reasons.append(view)
            evidence = self.new_goal_evidence_block(robot_id)
            if evidence:
                reasons.append(evidence)
        mapping = self.mapping_block(robot_id)
        if mapping:
            reasons.append(mapping)
        if self.db.one('SELECT 1 AS x FROM missions WHERE robot_id=? AND status IN ' + UNFINISHED_MISSION, (robot_id,)):
            reasons.append('MISSION_UNFINISHED')
        unresolved = self.unresolved_block(robot_id)
        if unresolved:
            reasons.append(unresolved)
        saved_map = self.saved_map_block(robot_id)
        if saved_map:
            reasons.append(saved_map)
        lease = self.lease_view(robot_id)
        if requester is not None and (not lease or lease['owner'] != requester):
            reasons.append('LEASE_REQUIRED')
        return {'ok': not reasons, 'reason': reasons[0] if reasons else None, 'reasons': reasons, 'judged_by': 'central_goal_gate',
                'costmap_checked': False, 'map_id': ctx and ctx['map_id'], 'map_version': ctx and ctx['map_version']}

    def create_distributed_mission(self, robot_id, goal, idempotency_key, note, created_by, lease_epoch, lease_id, map_ref):
        """호출자가 Fleet 잠금·트랜잭션 안에서 Lease 소유와 멱등 키를 이미 확인한 상태로 부른다."""
        from .service import ApiError
        ctx, reasons = self.gate_context(robot_id)
        if ctx is None:
            raise ApiError(409, 'central_goal_gate_not_ready', '; '.join(reasons)[:400])
        if ctx['gate_state'] != 'IDLE':
            raise ApiError(409, 'central_goal_busy', 'Central 게이트에 활성 목표가 있습니다')
        evidence = self.new_goal_evidence_block(robot_id)
        if evidence:
            raise ApiError(409, 'safety_evidence_not_ready', evidence + ' — 새 목표에 필요한 안전 증거가 확인되기 전에는 임무를 받지 않습니다')
        mapping = self.mapping_block(robot_id)
        if mapping:
            raise ApiError(409, 'mapping_active', mapping + ' — 맵핑이 STOPPED/IDLE로 확인되기 전에는 이동 임무를 받지 않습니다')
        if map_ref != (ctx['map_id'], ctx['map_version']):
            raise ApiError(409, 'map_binding_mismatch', '요청 지도와 Central의 현재 지도가 다릅니다')
        # RMF는 자체 nav graph 좌표와 지도 이름을 보내며 웹 지도 그림을 쓰지 않는다. 그 밖(웹 클릭)은 그림의 지도까지 맞아야 한다.
        if not str(created_by).startswith('rmf'):
            view = self.map_view_block(robot_id, ctx)
            if view:
                raise ApiError(409, 'map_view_stale', view + ' — 현재 지도 그림이 도착한 뒤 목표를 다시 지정하세요')
        lease = self.lease_view(robot_id)
        if not lease or (lease['owner'], lease['epoch'], lease['lease_id']) != (created_by, lease_epoch, lease_id):
            raise ApiError(409, 'lease_required', 'current lease id, epoch and owner required')
        if self.db.one('SELECT 1 AS x FROM missions WHERE robot_id=? AND status IN ' + UNFINISHED_MISSION, (robot_id,)):
            raise ApiError(409, 'robot_busy', '이전 임무가 끝나지 않았습니다')
        unresolved = self.unresolved_block(robot_id)
        if unresolved:
            raise ApiError(409, 'reconciliation_required', unresolved + ' — 이전 이동의 결과가 확인되기 전에는 새 임무를 받지 않습니다')
        saved_map = self.saved_map_block(robot_id)
        if saved_map:
            raise ApiError(409, 'saved_map_not_ready', saved_map + ' — 선택한 저장 지도의 적용과 위치추정이 확인되기 전에는 이동하지 않습니다')
        mid = 'm_' + uuid.uuid4().hex[:12]
        now = time.time()
        self.db.x('INSERT INTO missions(mission_id,robot_id,type,goal_json,idempotency_key,status,detail,created_by,note,created_at,updated_at) VALUES(?,?,?,?,?,?,?,?,?,?,?)',
                  (mid, robot_id, 'navigate_to_pose', json.dumps(goal), idempotency_key, 'QUEUED', 'created (Central gate judges execution)', created_by, note, now, now))
        self.db.x('INSERT INTO meta(k,v) VALUES(?,?)', ('admission:' + mid, json.dumps(
            {'distributed': True, 'context': ctx, 'lease_epoch': lease_epoch, 'lease_id': lease_id, 'lease_owner': created_by})))
        self.db.event('mission_created', f'distributed mission {mid} -> ({goal["x"]:.2f}, {goal["y"]:.2f}) by {created_by}', robot_id, mid)
        return mid

    def distributed_admission(self, mission_id):
        row = self.db.one('SELECT v FROM meta WHERE k=?', ('admission:' + mission_id,))
        try:
            a = json.loads(row['v']) if row else None
        except (TypeError, ValueError):
            return None
        return a if isinstance(a, dict) and a.get('distributed') is True else None

    def distributed_lease_ok(self, robot_id, adm):
        lease = self.lease_view(robot_id)
        return bool(lease and (lease['owner'], lease['epoch'], lease['lease_id']) == (adm['lease_owner'], adm['lease_epoch'], adm['lease_id']))

    def distributed_admission_ok(self, robot_id, adm):
        """전달 직전 재확인: Lease와 결속 문맥이 접수 때와 같고 게이트가 여전히 비어 있어야 한다."""
        ctx, _ = self.gate_context(robot_id)
        return bool(adm and ctx and self.distributed_lease_ok(robot_id, adm) and not self.mapping_block(robot_id)
                    and not self.unresolved_block(robot_id) and not self.saved_map_block(robot_id) and all(ctx[k] == adm['context'].get(k) for k in IDENTITY))

    def drive_op_map_block(self, robot_id, op):
        """저장 지도를 선택한 동안: 맵핑 시작·재개는 선택 해제가 먼저이고, arm은 적용·위치추정 확인(READY) 뒤에만."""
        if op in OPENING_MAPPING_OPS and self.central_map_selection(robot_id):
            return 'SAVED_MAP_SELECTED'
        return self.motion_map_block(robot_id)         # 선택이 없으면 실시간 지도 보고만 확인(신규 맵핑은 저장소 무관)

    def mapping_state_block(self, robot_id, op):
        """[D8] 시작은 맵핑이 꺼진 상태에서만, 재개는 정지가 확인된 PAUSED에서만. 모르면 차단(None=가능)."""
        if op not in OPENING_MAPPING_OPS:
            return None
        central = (((self.robots.get(robot_id) or {}).get('state') or {}).get('distributed') or {}).get('central') or {}
        gate = central.get('goal_gate') if isinstance(central.get('goal_gate'), dict) else {}
        mapping = gate.get('mapping')
        if op == 'mapping_start' and mapping not in MAPPING_QUIET:
            return 'MAPPING_NOT_STOPPED:%s' % (str(mapping)[:40] if mapping else 'UNKNOWN')
        if op == 'mapping_resume' and mapping != 'PAUSED':
            return 'MAPPING_NOT_PAUSED:%s' % (str(mapping)[:40] if mapping else 'UNKNOWN')
        return None

    def stop_requested_after(self, robot_id, seq):
        """[D8] 이 명령보다 뒤에 정지 방향 요청(disarm·pause·stop)이 접수됐는지. 먼저 만든 여는 요청이 정지를 뒤집지 못하게 한다."""
        rows = self.db.q("SELECT payload_json FROM commands WHERE robot_id=? AND type='distributed_op' AND seq>?", (robot_id, seq))
        return any(json.loads(row['payload_json']).get('op') in STOP_OPS for row in rows)

    def distributed_op_block(self, robot_id, payload, seq=None):
        """운영 요청을 지금 전달해도 되는지(None=가능). 접수 때의 조건이 바뀌었으면 전달·재전송하지 않는다. 정지 방향 요청은 항상 가능."""
        op = payload.get('op')
        if op in STOP_OPS:
            return None
        if op in OPENING_DRIVE_OPS and seq is not None and self.stop_requested_after(robot_id, seq):
            return 'SUPERSEDED_BY_STOP'
        r = self.robots[robot_id]
        lease = self.lease_view(robot_id)
        holder = payload.get('lease_owner') or payload.get('operator')     # [D16 A] 지정 Lease의 arm만 lease_owner를 싣는다
        if not lease or lease['owner'] != holder or lease['epoch'] != payload.get('lease_epoch'):
            return 'LEASE_CHANGED'
        if payload.get('lease_owner') and not (op == 'arm' and self.delegated_arm_allowed(robot_id, payload.get('operator'))):
            return 'LEASE_CHANGED'
        view = runtime_view(r)
        if view['central'] != 'ONLINE' or view['central_session'] != payload.get('central_session'):
            return 'CENTRAL_SESSION_CHANGED'
        if op == 'confirm_localization':
            invalid = self.map_invalid_reason(robot_id)
            if invalid:
                return 'SAVED_MAP_' + invalid
        if op == 'arm' and self.gate_authority_problem(robot_id):
            return self.gate_authority_problem(robot_id)               # [D17] 접수 뒤 게이트가 바뀌어도 전달하지 않는다
        if op == 'arm' and payload.get('map_permit') != self.map_permit_for(robot_id):
            return 'MAP_PERMIT_CHANGED'                # 접수 뒤 지도 선택이 바뀌면 전달하지 않는다
        if op in OPENING_DRIVE_OPS:
            unresolved = self.unresolved_block(robot_id)
            if unresolved:
                return unresolved
            blocked = self.drive_op_map_block(robot_id, op)
            if blocked:
                return blocked
        if op in OPENING_MAPPING_OPS:
            central = ((r.get('state') or {}).get('distributed') or {}).get('central') or {}
            gate = central.get('goal_gate') if isinstance(central.get('goal_gate'), dict) else {}
            if gate.get('armed') is not True or view['edge'] != 'ONLINE':
                return 'DRIVE_BLOCKED'
            if self.db.one('SELECT 1 AS x FROM missions WHERE robot_id=? AND status IN ' + UNFINISHED_MISSION, (robot_id,)):
                return 'MISSION_ACTIVE'
            return self.mapping_state_block(robot_id, op)
        return None

    def dispatch_distributed(self, robot_id, mission):
        adm = self.distributed_admission(mission['mission_id'])
        if not self.distributed_admission_ok(robot_id, adm):
            self.invalidate_movement(robot_id, 'Central/Edge 세대·지도·arm·Lease·맵핑 상태가 접수 후 바뀌었거나 차단됨')
            return
        if self.db.one("SELECT 1 AS x FROM commands WHERE mission_id=? AND type='navigate_to_pose'", (mission['mission_id'],)):
            return
        lease = self.lease_view(robot_id)
        now = time.time()
        cid = 'c_' + uuid.uuid4().hex[:12]
        expires = min(now + 30.0, lease['expires_at'])
        source = 'guidance' if str(adm['lease_owner']).startswith('rmf') else 'operator'
        context = {**adm['context'], 'lease_id': adm['lease_id'], 'lease_epoch': adm['lease_epoch'], 'source': source}
        self.db.x('INSERT INTO commands(command_id,robot_id,mission_id,type,payload_json,status,seq,created_at,expires_at) VALUES(?,?,?,?,?,?,?,?,?)',
                  (cid, robot_id, mission['mission_id'], 'navigate_to_pose', json.dumps(
                      {'goal': json.loads(mission['goal_json']), 'distributed_context': context}),
                   'PENDING', self.db.next_seq('cmd_seq'), now, expires))
        self.db.event('command_created', f'distributed command {cid} for mission {mission["mission_id"]}', robot_id, mission['mission_id'])

    def check_distributed_missions(self, robot_id):
        """상태 보고마다: Lease를 잃은 진행 임무는 취소를 요청한다(취소 접수 ≠ 실제 종료, 종료는 게이트 결과로만 반영)."""
        self.check_drive_authority(robot_id)       # [B1] 권한을 잃은 주행 승인·자동 맵핑은 임무가 없어도 정지시킨다
        session = runtime_view(self.robots[robot_id])['central_session']
        invalid_map = self.map_invalid_reason(robot_id)
        for m in self.db.q("SELECT * FROM missions WHERE robot_id=? AND status IN ('DISPATCHED','ACCEPTED','EXECUTING','CANCELING')", (robot_id,)):
            adm = self.distributed_admission(m['mission_id'])
            if not adm:
                continue
            if self.central_session_lost(robot_id, adm, session):
                # 게이트가 재시작됐다: 이전 목표의 실제 결과를 알 수 없다. 종료로 만들지 않고 불확실로 남긴다.
                reason = 'CENTRAL_SESSION_CHANGED: goal outcome unknown after Central gate restart'
                for c in self.db.q(f"SELECT * FROM commands WHERE mission_id=? AND type='navigate_to_pose' AND {NAV_OPEN}", (m['mission_id'],)):
                    self.require_reconciliation(c, reason)
                    self.robots[robot_id]['reconciliation_required'] = True
                continue
            lost = not self.distributed_lease_ok(robot_id, adm)
            # 임무 중에 서버 밖에서 맵핑이 켜지거나 지도가 선택과 달라진 경우도 정지 방향(취소)만 요청한다.
            mapping = not lost and self.mapping_reported_active(robot_id)
            wrong_map = not lost and not mapping and (invalid_map is not None
                                                     or self.central_map_view(robot_id)['state'] in MAP_WRONG_STATES)
            if not (lost or mapping or wrong_map):
                continue
            who = 'lease-lost' if lost else ('mapping-active' if mapping else 'saved-map-mismatch')
            if not m['cancel_requested']:
                self.cancel_mission(m['mission_id'], who)
            elif self.cancel_view(m)['auto_retry_allowed'] and self._goal_tracked(robot_id, m['mission_id']):
                # 앞선 취소의 결과가 없는데 목표가 아직 추적 중이면 간격 제한 안에서 다시 요청한다.
                self.cancel_mission(m['mission_id'], who)
        try:                                       # 임무 취소를 먼저 요청한다. disarm 쪽의 실패가 취소를 막지 않는다.
            self.disarm_for_invalid_map(robot_id)
        except Exception as e:                     # noqa: BLE001 — 기록하고 다음 보고에서 다시 시도한다
            self._guide_warn('map_disarm', 'disarm request for invalid map failed: %s' % type(e).__name__)

    @staticmethod
    def _map_stop_key(robot_id):
        return 'map_stop_pending:' + robot_id

    def map_stop_pending(self, robot_id):
        """[D8] 지도 무효화로 disarm을 요청했고, 게이트의 현재 보고가 승인 해제를 아직 확인하지 않은 상태."""
        return bool(self.db.one('SELECT 1 AS x FROM meta WHERE k=?', (self._map_stop_key(robot_id),)))

    def disarm_for_invalid_map(self, robot_id):
        """[D8] 주행 승인이 남은 채 지도가 쓸 수 없게 되면(검증 폐기·거부·격리·변조·선택 해제) 정지 방향 disarm을 요청한다.

        요청이나 접수는 정지 확인이 아니다. 지금의 Central 보고가 armed=False일 때까지 미확인으로 남겨 새 arm·임무를 막고,
        앞 disarm의 결과가 나온 뒤에도 승인이 남아 있으면 다시 요청한다. 지도가 다시 VERIFIED가 돼도 자동 arm은 없다."""
        r = self.robots.get(robot_id)
        view = runtime_view(r) if r else {}
        if view.get('central') != 'ONLINE':
            return
        central = ((r.get('state') or {}).get('distributed') or {}).get('central') or {}
        gate = central.get('goal_gate') if isinstance(central.get('goal_gate'), dict) else {}
        if gate.get('armed') is False:
            self.db.x('DELETE FROM meta WHERE k=?', (self._map_stop_key(robot_id),))
            return
        if gate.get('armed') is not True:
            return
        reason = self.map_invalid_reason(robot_id)
        if reason is None:
            state = self.central_map_view(robot_id)['state']
            reason = state if state in MAP_INVALID_STATES else None
        pending = self.map_stop_pending(robot_id)
        if reason is None and not pending:
            return
        if not pending:
            self.db.x('INSERT INTO meta(k,v) VALUES(?,?)', (self._map_stop_key(robot_id), reason))
            self.db.event('map_invalid_disarm', 'saved map unusable (%s): disarm requested' % reason, robot_id, level='warning')
        if 'disarm' in self.pending_distributed_ops(robot_id):
            return
        now = time.time()
        cid = 'c_' + uuid.uuid4().hex[:12]
        payload = {'op': 'disarm', 'name': '', 'central_session': view['central_session'], 'map_id': view['map_id'],
                   'operator': 'server:map-invalid', 'lease_epoch': None}
        self.db.x('INSERT INTO commands(command_id,robot_id,mission_id,type,payload_json,status,seq,created_at,expires_at) VALUES(?,?,?,?,?,?,?,?,?)',
                  (cid, robot_id, None, 'distributed_op', json.dumps(payload), 'PENDING', self.db.next_seq('cmd_seq'), now, now + 10.0))

    def request_distributed_op(self, robot_id, principal, body):
        """관리자 전용 운영 요청(arm·disarm·맵핑·저장·위치 확정). 결과는 Agent의 ACK와 게이트 상태로 확인한다."""
        from .service import ApiError
        if not self.gate_enabled():
            raise ApiError(409, 'central_goal_gate_unavailable', 'Central 목표 게이트 연결이 꺼져 있습니다')
        if principal.role != 'admin':
            raise ApiError(403, 'forbidden', 'admin only')
        op = body.get('op') if isinstance(body, dict) else None
        if op not in OPS:
            raise ApiError(400, 'bad_op', 'op must be one of ' + ','.join(OPS))
        name = body.get('name', '')
        if op == 'save' and not (isinstance(name, str) and SAVE_NAME_RE.fullmatch(name)):
            raise ApiError(400, 'bad_name', 'save requires a simple name')
        # [D8] 층을 지정한 SAVE는 저장 뒤 UNVERIFIED MapVersion으로 등록한다. 지정하지 않으면 Central에 파일만 남는다.
        if op != 'save' and (body.get('floor_id') is not None or body.get('area_id') is not None):
            raise ApiError(400, 'bad_op', 'floor_id/area_id are only valid for save')
        if op == 'save' and body.get('floor_id') is None and body.get('area_id') is not None:
            raise ApiError(400, 'invalid_floor', 'area_id requires floor_id')
        with self.lock, self.db.transaction():
            r = self.robots.get(robot_id)
            if r is None:
                raise ApiError(404, 'unknown_robot', 'unknown robot')
            lease = self.lease_view(robot_id)
            # 정지 방향(disarm·pause·stop)은 Lease 없이도 받는다. 이동을 여는 방향은 관리자 본인의 Lease가 필요하다.
            # [D16 A] 예외는 arm 하나: 그 관리자가 RMF에 지정한 현재 Lease. 맵핑·저장·위치 확정은 본인 Lease만.
            delegated = bool(op == 'arm' and lease and lease['owner'] != principal.name
                             and self.delegated_arm_allowed(robot_id, principal.name))
            if op not in STOP_OPS and (not lease or (lease['owner'] != principal.name and not delegated)
                                                                         or body.get('lease_epoch') != lease['epoch']):
                raise ApiError(409, 'lease_required', '관리자 본인의 현재 Lease가 필요합니다')
            view = runtime_view(r)
            if view['central'] != 'ONLINE':
                raise ApiError(409, 'central_offline', 'Central 상태 보고가 없습니다')
            # 두 번 누름·요청 재생: 이동을 여는 요청은 앞 요청의 결과가 나오기 전에 다시 만들지 않는다.
            if op not in STOP_OPS and op in self.pending_distributed_ops(robot_id):
                raise ApiError(409, 'op_in_progress', '같은 운영 요청의 결과가 아직 없습니다. 다시 보내지 마세요')
            if op == 'confirm_localization':          # [D8] 쓸 수 없는 저장 지도의 위치 확정은 받지 않는다
                invalid = self.map_invalid_reason(robot_id)
                if invalid:
                    raise ApiError(409, 'saved_map_not_ready', 'BLOCKED: SAVED_MAP_' + invalid)
            if op in OPENING_DRIVE_OPS:
                if self.drive_revocation(robot_id) is not None:      # [B1] 앞 승인의 폐기가 확인되기 전에는 새로 열지 않는다
                    raise ApiError(409, 'drive_authority_revoking', 'BLOCKED: ' + REVOKE_PENDING)
                generation = self.generation_block(robot_id)         # [D17]
                if not generation and op == 'arm':
                    generation = self.gate_authority_problem(robot_id)
                if generation:
                    raise ApiError(409, generation.lower(), 'BLOCKED: %s — 제어권을 다시 획득해야 할 수 있습니다' % generation)
                unresolved = self.unresolved_block(robot_id)
                if unresolved:
                    raise ApiError(409, 'reconciliation_required', 'BLOCKED: ' + unresolved)
                blocked = self.drive_op_map_block(robot_id, op)
                if blocked:
                    raise ApiError(409, 'saved_map_not_ready', 'BLOCKED: ' + blocked)
            # 구동이 막힌 상태(arm 없음·Edge 보고 없음)에서는 이동을 여는 맵핑 요청을 게이트까지 보내지 않고 사유와 함께 거부한다.
            if op in OPENING_MAPPING_OPS:
                central = ((r.get('state') or {}).get('distributed') or {}).get('central') or {}
                gate = central.get('goal_gate') if isinstance(central.get('goal_gate'), dict) else {}
                blocked = [x for x, bad in (('NOT_ARMED', gate.get('armed') is not True), ('EDGE_%s' % view['edge'], view['edge'] != 'ONLINE')) if bad]
                if blocked:
                    raise ApiError(409, 'drive_blocked', 'BLOCKED: ' + ', '.join(blocked))
            if op in OPENING_MAPPING_OPS and self.db.one(
                    'SELECT 1 AS x FROM missions WHERE robot_id=? AND status IN ' + UNFINISHED_MISSION, (robot_id,)):
                raise ApiError(409, 'mission_active', '끝나지 않은 이동 임무가 있어 맵핑을 시작·재개할 수 없습니다')
            blocked = self.mapping_state_block(robot_id, op)
            if blocked:
                raise ApiError(409, 'mapping_state_conflict', 'BLOCKED: ' + blocked)
            target = self._save_target(body) if op == 'save' and body.get('floor_id') is not None else None
            now = time.time()
            cid = 'c_' + uuid.uuid4().hex[:12]
            payload = {'op': op, 'name': name, 'central_session': view['central_session'], 'map_id': view['map_id'],
                       'operator': principal.name, 'lease_epoch': lease['epoch'] if lease else None}
            if target:
                payload['registry_target'] = target
            if delegated:
                payload['lease_owner'] = lease['owner']
            if op == 'arm':                            # [D12] 저장 지도를 선택한 arm에만 서버가 계산한 허가를 싣는다
                permit = self.map_permit_for(robot_id)
                if permit:
                    payload['map_permit'] = permit
                authority = self.arm_authority(robot_id, lease)      # [D17] 게이트·central_net 대조용 도장
                if authority:
                    payload['authority'] = authority
            self.db.x('INSERT INTO commands(command_id,robot_id,mission_id,type,payload_json,status,seq,created_at,expires_at) VALUES(?,?,?,?,?,?,?,?,?)',
                      (cid, robot_id, None, 'distributed_op', json.dumps(payload), 'PENDING', self.db.next_seq('cmd_seq'), now, now + 10.0))
            if op in OPENING_DRIVE_OPS:                # [B1] 이 요청의 운영 권한을 기록한다(Lease 상실 판정의 기준)
                self.bind_drive_authority(robot_id, lease, cid, view['central_session'])
            self.db.event('distributed_op', f'{principal.name}: {op}', robot_id)
        return {'command_id': cid, 'status': 'PENDING', 'op': op}

    def distributed_command_view(self, robot_id, command_id):
        c = self.db.one("SELECT command_id,type,status,detail FROM commands WHERE command_id=? AND robot_id=? AND type='distributed_op'",
                        (command_id, robot_id))
        from .service import ApiError
        if c is None:
            raise ApiError(404, 'unknown_command', 'no such distributed operation')
        return c

    # ------------------------------------------------------------ [D8] 분산 SAVE → Registry
    def distributed_save_register(self, robot_id, boot, body):
        """접수된 SAVE 운영 요청을 맡은 Agent가 게이트가 저장한 PGM·YAML을 올린다. 항상 UNVERIFIED, pose graph 없음.

        확인: 이 Agent 세션이 맡은 SAVE 명령, 등록 대상 층이 요청에 있음, 게이트가 보고한 해시(Agent가 전달)와 받은 바이트 일치,
        기존 업로드 검증(미탐색 칸이 자유 공간이 되는 임계값 거부 포함). 같은 명령의 재전송은 첫 결과를 돌려준다."""
        from .map_registry import MapRegistryError, parse_ros_map_yaml
        from .service import ApiError
        if not self.gate_enabled():
            raise ApiError(409, 'central_goal_gate_unavailable', 'Central 목표 게이트 연결이 꺼져 있습니다')
        reg = self.map_registry
        if reg is None:
            raise ApiError(404, 'registry_unavailable', 'map registry unavailable')
        with self.lock:
            self.check_session(robot_id, boot)
            c = self.db.one("SELECT * FROM commands WHERE command_id=? AND robot_id=? AND type='distributed_op'",
                            (body.get('command_id'), robot_id))
            payload = json.loads(c['payload_json']) if c else {}
            target = payload.get('registry_target')
            if not c or payload.get('op') != 'save' or not target or c['owner_boot_id'] != boot:
                raise ApiError(403, 'invalid_save_command', 'owned save command with a registry target required')
            try:
                yaml_bytes = base64.b64decode(body['yaml_b64'], validate=True)
                pgm_bytes = base64.b64decode(body['pgm_b64'], validate=True)
            except (KeyError, TypeError, ValueError):
                raise ApiError(400, 'invalid_map', 'yaml_b64 and pgm_b64 required')
            if not yaml_bytes or not pgm_bytes or len(yaml_bytes) + len(pgm_bytes) > SAVE_FILE_LIMIT:
                raise ApiError(413, 'too_large', 'empty or oversized map files')
            checks = {'yaml_sha256': hashlib.sha256(yaml_bytes).hexdigest(), 'pgm_sha256': hashlib.sha256(pgm_bytes).hexdigest()}
            claimed = body.get('gate_sha256')
            if not isinstance(claimed, dict) or {k: claimed.get(k) for k in checks} != checks:
                raise ApiError(422, 'transfer_corrupt', 'received files differ from the hashes the gate reported')
            key = 'distributed_save:' + c['command_id']
            done = self.db.one('SELECT v FROM meta WHERE k=?', (key,))
            if done:
                previous = json.loads(done['v'])
                if previous['sha256'] != checks:
                    raise ApiError(409, 'save_conflict', 'this save was already registered with different files')
                return dict(previous, duplicate=True)
            if c['status'] not in ('SENT', 'ACCEPTED', 'EXECUTING'):
                raise ApiError(409, 'save_not_active', 'command is %s: a late upload is refused' % c['status'])
            session = 'dsave_' + c['command_id']
            request = {'floor_id': target['floor_id'], 'area_id': target.get('area_id'), 'threshold_policy': 'reject',
                       'lineage': {'mapping_mode': 'NEW_MAP', 'session_id': session}}
            try:
                # 게이트는 <이름>.yaml/<이름>.pgm으로 저장한다. 번들 규칙은 map.pgm이므로 image 줄만 바꾸고 원본 해시를 남긴다
                # (register_map_bundle_from_dir의 정규화와 같은 방식). 다른 파일을 가리키는 YAML은 받지 않는다.
                image = parse_ros_map_yaml(yaml_bytes, expected_image_name='')['image']
                if image not in (payload['name'] + '.pgm', 'map.pgm'):
                    raise ApiError(422, 'map_registry_rejected', 'map.yaml image %r is not the saved file' % image[:80])
                stored = re.sub(r'(?m)^(\s*image\s*:\s*).*$', r'\1map.pgm', yaml_bytes.decode('utf-8'), count=1).encode('utf-8')
                expected = {'yaml_sha256': hashlib.sha256(stored).hexdigest(), 'pgm_sha256': checks['pgm_sha256']}
                prep = reg._prepare_web_upload(request, stored, pgm_bytes, None, None, expected, payload['operator'])
                grid = body.get('grid_hash')
                evidence = dict(prep['evidence'], method='distributed_save', command_id=c['command_id'], robot_id=robot_id,
                                gate_saved_sha256=checks, image_line_normalized_from=image,
                                operator=payload['operator'], agent_boot_id=boot, central_session=payload.get('central_session'),
                                gate_grid_hash=grid[:128] if isinstance(grid, str) else None,
                                posegraph='NOT_SAVED (Central gate saves raster only; mapping cannot be continued from this version)',
                                restore_capability='RASTER_ONLY_NOT_RESTORABLE', saved_name=payload['name'],
                                field_verification='UNVERIFIED (saved from the live SLAM map; no localization or navigation trial)')
                result = reg.register_map_bundle(
                    floor_id=target['floor_id'], label=('dsave_' + payload['name'])[:64], yaml_bytes=prep['yaml_bytes'], pgm_bytes=pgm_bytes,
                    posegraph_bytes=None, posegraph_data_bytes=None, source_mode='SLAM_SAVED_BUNDLE',
                    verification_status='UNVERIFIED', verification_evidence=evidence,
                    expected_checksums=prep['expected_checksums'], actor=robot_id, actor_role='agent')
                mvid = result['map_version']['map_version_id']
                if prep['area_id'] is not None:
                    reg.link_map_version_area(mvid, prep['area_id'], actor=robot_id)
                if result['created']:
                    reg.record_lineage(mvid, parent_map_version_id=None, mapping_mode='NEW_MAP', session_id=session, actor=robot_id)
                integrity = reg.verify_bundle_integrity(mvid)
                if not integrity.get('ok'):
                    raise ApiError(500, 'registry_integrity_failed', 'registered map bundle integrity check failed')
            except MapRegistryError as exc:
                raise ApiError(422 if exc.status in (409, 422) else exc.status, 'map_registry_rejected',
                               ('%s: %s' % (getattr(exc, 'code', 'rejected'), exc))[:300])
            out = {'map_version_id': mvid, 'created': result['created'], 'sha256': checks, 'area_id': prep['area_id'],
                   'verification_status': result['map_version'].get('verification_status')}
            self.db.x('INSERT INTO meta(k,v) VALUES(?,?)', (key, json.dumps(out)))
            self.db.event('distributed_save_registered', 'map version %s (UNVERIFIED)' % mvid, robot_id, data={'map_version_id': mvid})
            return out
