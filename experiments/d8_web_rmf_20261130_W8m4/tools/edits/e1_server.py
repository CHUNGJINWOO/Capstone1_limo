"""[D8] 서버 변경(한 번만 적용). 각 치환은 정확히 한 곳이어야 한다."""
import sys
from pathlib import Path

FC = Path(sys.argv[1])
S = FC / 'server/fleet_server'


def sub(path, old, new):
    text = path.read_text()
    assert text.count(old) == 1, (path.name, text.count(old), old[:80])
    path.write_text(text.replace(old, new))


m = S / 'map_apply.py'
sub(m, """        if rec is None:
            return out
""", """        if rec is None:
            # [D8] Central이 저장 지도(AMCL) 모드를 보고하는데 선택 기록이 없으면, 어떤 등록 지도인지도 검증 상태도 알 수 없다.
            return dict(out, state='SELECTION_REQUIRED') if view.get('slam') == 'SAVED_MAP' else out
""")
sub(m, """        if self._map_quarantined(mvid) is not False:
            return state('REGISTRY_MAP_QUARANTINED')
        if (view.get""", """        if self._map_quarantined(mvid) is not False:
            return state('REGISTRY_MAP_QUARANTINED')
        # [D8] 검증 상태는 선택 시점의 사본이 아니라 지금의 Registry 값으로 판정한다(선택 뒤 폐기·거부 반영).
        status = self._map_row(mvid)['verification_status']
        out['selected']['current_verification_status'] = status
        if status in ('REVOKED', 'REJECTED'):
            return state('REGISTRY_MAP_REVOKED')
        if (view.get""")
sub(m, """        if view.get('localization') != 'CONFIRMED':
            return state('LOCALIZATION_UNCONFIRMED')
        return state('READY')""", """        if view.get('localization') != 'CONFIRMED':
            return state('LOCALIZATION_UNCONFIRMED')
        # [D8] 적용과 위치추정 확인(위치추정 시험)은 UNVERIFIED 지도로도 할 수 있지만, 주행 승인(arm·임무)은 VERIFIED만 연다.
        if status != 'VERIFIED':
            return state('MAP_UNVERIFIED')
        return state('READY')""")

g = S / 'distributed_gate.py'
sub(g, "MAP_WRONG_STATES = ('SELECTION_RECORD_INVALID', 'REGISTRY_MAP_INTEGRITY_FAILED', 'REGISTRY_MAP_QUARANTINED', 'SELECTED_NOT_APPLIED', 'CONTENT_MISMATCH')",
    "MAP_WRONG_STATES = ('SELECTION_RECORD_INVALID', 'SELECTION_REQUIRED', 'REGISTRY_MAP_INTEGRITY_FAILED', 'REGISTRY_MAP_QUARANTINED',\n"
    "                    'REGISTRY_MAP_REVOKED', 'MAP_UNVERIFIED', 'SELECTED_NOT_APPLIED', 'CONTENT_MISMATCH')")
sub(g, """OP_PENDING_WINDOW_S = 40.0""", """SAVE_NAME_RE = re.compile(r'[A-Za-z0-9_-]{1,64}')
SAVE_FILE_LIMIT = 40 * 1024 * 1024     # 두 파일의 원본 크기 합. HTTP 본문 상한(MAX_MAPPING_BUNDLE)이 먼저 적용된다
OP_PENDING_WINDOW_S = 40.0""")
sub(g, """import json
import math
import time
import uuid
""", """import base64
import hashlib
import json
import math
import re
import time
import uuid
""")
sub(g, """    def distributed_op_block(self, robot_id, payload):""", """    def mapping_state_block(self, robot_id, op):
        \"\"\"[D8] 시작은 맵핑이 꺼진 상태에서만, 재개는 정지가 확인된 PAUSED에서만. 모르면 차단(None=가능).\"\"\"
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

    def distributed_op_block(self, robot_id, payload):""")
sub(g, """            if self.db.one('SELECT 1 AS x FROM missions WHERE robot_id=? AND status IN ' + UNFINISHED_MISSION, (robot_id,)):
                return 'MISSION_ACTIVE'
        return None""", """            if self.db.one('SELECT 1 AS x FROM missions WHERE robot_id=? AND status IN ' + UNFINISHED_MISSION, (robot_id,)):
                return 'MISSION_ACTIVE'
            return self.mapping_state_block(robot_id, op)
        return None""")
sub(g, """        name = body.get('name', '')
        if op == 'save' and not (isinstance(name, str) and name.replace('_', '').replace('-', '').isalnum() and len(name) <= 64):
            raise ApiError(400, 'bad_name', 'save requires a simple name')
""", """        name = body.get('name', '')
        if op == 'save' and not (isinstance(name, str) and SAVE_NAME_RE.fullmatch(name)):
            raise ApiError(400, 'bad_name', 'save requires a simple name')
        # [D8] 층을 지정한 SAVE는 저장 뒤 UNVERIFIED MapVersion으로 등록한다. 지정하지 않으면 Central에 파일만 남는다.
        if op != 'save' and (body.get('floor_id') is not None or body.get('area_id') is not None):
            raise ApiError(400, 'bad_op', 'floor_id/area_id are only valid for save')
        if op == 'save' and body.get('floor_id') is None and body.get('area_id') is not None:
            raise ApiError(400, 'invalid_floor', 'area_id requires floor_id')
""")
sub(g, """            if op in OPENING_MAPPING_OPS and self.db.one(
                    'SELECT 1 AS x FROM missions WHERE robot_id=? AND status IN ' + UNFINISHED_MISSION, (robot_id,)):
                raise ApiError(409, 'mission_active', '끝나지 않은 이동 임무가 있어 맵핑을 시작·재개할 수 없습니다')
""", """            if op in OPENING_MAPPING_OPS and self.db.one(
                    'SELECT 1 AS x FROM missions WHERE robot_id=? AND status IN ' + UNFINISHED_MISSION, (robot_id,)):
                raise ApiError(409, 'mission_active', '끝나지 않은 이동 임무가 있어 맵핑을 시작·재개할 수 없습니다')
            blocked = self.mapping_state_block(robot_id, op)
            if blocked:
                raise ApiError(409, 'mapping_state_conflict', 'BLOCKED: ' + blocked)
            target = self._save_target(body) if op == 'save' and body.get('floor_id') is not None else None
""")
sub(g, """                       'operator': principal.name, 'lease_epoch': lease['epoch'] if lease else None}
""", """                       'operator': principal.name, 'lease_epoch': lease['epoch'] if lease else None}
            if target:
                payload['registry_target'] = target
""")
g.write_text(g.read_text().rstrip('\n') + """

    # ------------------------------------------------------------ [D8] 분산 SAVE → Registry
    def distributed_save_register(self, robot_id, boot, body):
        \"\"\"접수된 SAVE 운영 요청을 맡은 Agent가 게이트가 저장한 PGM·YAML을 올린다. 항상 UNVERIFIED, pose graph 없음.

        확인: 이 Agent 세션이 맡은 SAVE 명령, 등록 대상 층이 요청에 있음, 게이트가 보고한 해시(Agent가 전달)와 받은 바이트 일치,
        기존 업로드 검증(미탐색 칸이 자유 공간이 되는 임계값 거부 포함). 같은 명령의 재전송은 첫 결과를 돌려준다.\"\"\"
        from .map_registry import MapRegistryError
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
                prep = reg._prepare_web_upload(request, yaml_bytes, pgm_bytes, None, None, dict(checks), payload['operator'])
                grid = body.get('grid_hash')
                evidence = dict(prep['evidence'], method='distributed_save', command_id=c['command_id'], robot_id=robot_id,
                                operator=payload['operator'], agent_boot_id=boot, central_session=payload.get('central_session'),
                                gate_grid_hash=grid[:128] if isinstance(grid, str) else None,
                                posegraph='NOT_SAVED (Central gate saves raster only; mapping cannot be continued from this version)',
                                field_verification='UNVERIFIED (saved from the live SLAM map; no localization or navigation trial)')
                result = reg.register_map_bundle(
                    floor_id=target['floor_id'], label='dsave_' + payload['name'], yaml_bytes=prep['yaml_bytes'], pgm_bytes=pgm_bytes,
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
""")

h = S / 'http_api.py'
sub(h, """            if sub == '/agent/mapping-map':""", """            if sub == '/agent/distributed-save':
                if method != 'POST': raise ApiError(405,'method_not_allowed','POST only')
                if not upload_slots.acquire(timeout=MAP_UPLOAD_WAIT_S):
                    self.close_connection=True; raise ApiError(503,'busy','map upload busy')
                try:
                    raw=self._raw_body_limited(MAX_MAPPING_BUNDLE)
                    try: b=json.loads(raw)
                    except ValueError: raise ApiError(400,'bad_json','invalid JSON')
                    if not isinstance(b,dict): raise ApiError(400,'bad_json','object required')
                    rid=b.get('robot_id')
                    if not isinstance(rid,str) or not re.fullmatch(r'[A-Za-z0-9_.-]{1,64}',rid): raise ApiError(400,'bad_robot_id','invalid robot id')
                    if not p.can_act_as_agent(rid): raise ApiError(403,'forbidden','agent identity mismatch')
                    return self._send(200, fleet.distributed_save_register(rid, b.get('agent_boot_id'), b))
                finally: upload_slots.release()
            if sub == '/agent/mapping-map':""")

s = S / 'safety.py'
sub(s, """        execution = state.get('execution')
        if not isinstance(execution,dict) or 'active' not in execution""", """        # [D8] Agent가 불러올 때 받은 map_verified는 그 뒤의 폐기·거부를 모른다. Registry에 있는 지도면 지금 상태를 다시 본다.
        registry = getattr(self, 'map_registry', None)
        if registry is not None:
            row = registry.one('SELECT verification_status FROM map_versions WHERE map_version_id=?', (mv,))
            if row is not None and row['verification_status'] != 'VERIFIED':
                return self._sc_fail(robot_id, 'MAP_NOT_VERIFIED_IN_REGISTRY')
        execution = state.get('execution')
        if not isinstance(execution,dict) or 'active' not in execution""")
print('server edits applied')
