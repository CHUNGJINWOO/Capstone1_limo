"""[D8 S1] 사용자 결정(2026-11-30) 반영: 임무 유형별 승인.

- 저장 지도 기반 주행(fail-closed): 연결된 Map Registry의 지금 상태가 VERIFIED·비격리·무결이고, 로봇이 불러온 지도의 해시가 같고,
  위치 정합과 Mission Admission이 있어야 한다. 저장소가 없거나 확인할 수 없으면 거부. UNVERIFIED는 등록·조회·표시만.
- 신규 자동 맵핑: 저장소와 무관하게 기존 센서·SLAM·TF·안전 승인 조건(게이트)과 현재 실시간 지도 보고로 승인한다.
- Pose Graph 복구(CONTINUE_MAP): 별도의 Anchor·복구 검증이 필요하며 서버에 그 근거 저장이 아직 없으므로 거부한다.
- 실차(또는 환경을 알 수 없는 경우)에는 검증 근거 scope가 'field'인 VERIFIED만 쓴다. 시험·시뮬 검증 자료는 실차에서 거부.
"""
import sys
from pathlib import Path

S = Path(sys.argv[1]) / 'server/fleet_server'


def sub(name, old, new):
    p = S / name
    text = p.read_text()
    assert text.count(old) == 1, (name, text.count(old), old[:90])
    p.write_text(text.replace(old, new))


def cut(name, start, end, new):
    p = S / name
    text = p.read_text()
    assert text.count(start) == 1 and text.count(end) == 1, (name, start[:60], text.count(start), text.count(end))
    i, j = text.index(start), text.index(end)
    p.write_text(text[:i] + new + text[j:])


# ---------------------------------------------------------------- safety.py: 저장 지도 주행 조건(단일 구성과 공통 판정)
cut('safety.py', """        if self.map_registry_lost():""", """        execution = state.get('execution')""",
    """        # [D8] 저장 지도 주행은 지금의 Registry와 로봇이 불러온 지도 해시로만 연다(저장소 없음·확인 불가는 거부).
        # 종료 검토(operator_terminal_review)는 주행을 열지 않으므로 지도 때문에 불확실 상태에 갇히지 않게 이 조건을 보지 않는다.
        if not operator_terminal_review:
            problem = (self.saved_map_driving_problem(mv, single_config_is_real(r)) or self.loaded_map_problem(robot_id, mv))
            if problem:
                return self._sc_fail(robot_id, problem)
""")
sub('safety.py', """class SafetyMixin:
    def agent_contract_ok(self, robot_id):""", """NON_REAL_PROFILES = ('gazebo', 'mock', 'development')   # 게이트 안전 프로파일 중 실차가 아닌 것. 모르는 값·없음은 실차로 본다
FIELD_SCOPE = 'field'                                   # 실차에서 쓸 수 있는 검증 근거의 scope. 시험·시뮬 자료는 이 값을 쓰지 않는다


def single_config_is_real(robot):
    \"\"\"단일 구성에서 모의·시뮬레이션이라고 Agent가 밝히지 않으면 실차로 본다.\"\"\"
    agent = (robot or {}).get('agent') or {}
    return not (agent.get('simulated') is True and agent.get('mode') in ('mock', 'sim'))


class SafetyMixin:
    def saved_map_driving_problem(self, mvid, real):
        \"\"\"[D8] 이 등록 지도 버전으로 주행해도 되는지. None 또는 거부 사유. 확인할 수 없으면 거부한다.\"\"\"
        if self.map_registry is None:
            return 'MAP_REGISTRY_REQUIRED'
        try:
            row = self._map_row(mvid)
            if row is None:
                return 'MAP_NOT_IN_REGISTRY'
            if row['verification_status'] != 'VERIFIED':
                return 'MAP_NOT_VERIFIED'
            if self._map_quarantined(mvid) is not False:
                return 'MAP_QUARANTINED_OR_UNKNOWN'
            if not self._map_integrity_ok(mvid):
                return 'MAP_INTEGRITY_FAILED'
            if real and self._map_verification_scope(mvid) != FIELD_SCOPE:
                return 'MAP_VERIFICATION_NOT_FIELD'
        except Exception:                                  # noqa: BLE001 — 조회 실패는 통과가 아니다
            return 'MAP_STATUS_UNKNOWN'
        return None

    def _map_verification_scope(self, mvid):
        row = self.map_registry.one('SELECT verification_evidence_json FROM map_versions WHERE map_version_id=?', (mvid,))
        evidence = json.loads(row['verification_evidence_json'])
        return evidence.get('scope') if isinstance(evidence, dict) else None

    def loaded_map_problem(self, robot_id, mvid):
        \"\"\"[D8] 로봇이 불러온 지도가 지금 Registry의 그 버전과 같은 파일인지(서버가 기록한 불러오기 요청의 PGM 해시).\"\"\"
        try:
            loaded = self._nav_load(robot_id)
            row = self._map_row(mvid)
            if (not loaded or loaded.get('map_version_id') != mvid or not loaded.get('pgm_sha256')
                    or row is None or loaded['pgm_sha256'] != row['pgm_sha256']):
                return 'MAP_LOADED_HASH_UNPROVEN'
        except Exception:                                  # noqa: BLE001
            return 'MAP_STATUS_UNKNOWN'
        return None

    def agent_contract_ok(self, robot_id):""")

# ---------------------------------------------------------------- navigation.py: UNVERIFIED는 불러오지 않는다
sub('navigation.py', """        sha = mv.get('sha256') or {}
        status = mv.get('verification_status')""", """        problem = self.saved_map_driving_problem(mvid, single_config_is_real(self.robots.get(robot_id)))
        if problem:      # [D8] UNVERIFIED 지도는 등록·조회·표시만 한다. 위치추정 시험을 위한 불러오기도 열지 않는다.
            self.db.event('navigation_load_refused', f'{mvid}: {problem}', robot_id, level='warning')
            raise ApiError(409, 'map_not_verified', f'저장 지도 불러오기 거부({problem}): 검증(VERIFIED)된 버전만 사용할 수 있습니다')
        sha = mv.get('sha256') or {}
        status = mv.get('verification_status')""")
sub('navigation.py', """  passes `verify_bundle_integrity` on disk. UNVERIFIED versions may be loaded (localization tests), but the Safety
  Context then reports map_verified=false and NO mission is admitted; nothing is promoted here.""",
    """  passes `verify_bundle_integrity` on disk. Only VERIFIED versions may be loaded (2026-11-30: UNVERIFIED maps are
  register / view / display only; a real robot additionally needs field-scope verification evidence). Nothing is promoted here.""")
sub('navigation.py', """import base64, json, math, time
""", """import base64, json, math, time

from .safety import single_config_is_real
""")

# ---------------------------------------------------------------- mapping.py: Pose Graph 복구는 별도 조건
sub('mapping.py', """            plan['parent_map_version_id'] = parent
        return plan""", """            problem = self.recovery_admission_problem(parent)
            if problem:
                raise ApiError(409, 'recovery_evidence_unavailable',
                               f'Pose Graph 복구(이어서 맵핑)는 저장 때 만든 Anchor와 복구 검증이 필요합니다: {problem}')
            plan['parent_map_version_id'] = parent
        return plan

    def recovery_admission_problem(self, parent_map_version_id):
        \"\"\"[D8] Pose Graph 복구의 승인 조건(신규 맵핑·저장 지도 주행과 별개). None 또는 거부 사유.

        필요한 것은 저장 때 만든 Anchor 원본과 그 manifest에 묶인 복구 검증 결과다. Fleet 서버에는 아직 이를 보관·확인할 곳이
        없으므로 항상 거부한다(Claude-05와 협의 중). 위치추정 확인이나 지도 VERIFIED가 이 조건을 대신하지 않는다.\"\"\"
        return 'ANCHOR_RESTORE_EVIDENCE_UNAVAILABLE'""")

# ---------------------------------------------------------------- map_apply.py
sub('map_apply.py', """        if mode == 'SAVED_MAP':
            return 'SELECTION_REQUIRED'
        if self.map_registry_lost():
            return 'REGISTRY_UNAVAILABLE'
""", """        if mode == 'SAVED_MAP':
            return 'SELECTION_REQUIRED'
""")
cut('map_apply.py', """        try:
            registered = self.map_registry is not None and self._map_row(view.get('map_id')) is not None""",
    """    def _registry_location(self, map_version_id):""", """        return 'NONE'

""")
sub('map_apply.py', """        \"\"\"[D8] 선택한 저장 지도가 없을 때의 상태. NONE(지도 검사 통과)은 **지금의** Central 보고가 실시간 SLAM이라고 확인할 때뿐이다.

        판정 근거는 게이트가 낸 지도의 live 값(Agent가 'LIVE'/'SAVED_MAP'으로 옮김)이며 지도 이름으로 추측하지 않는다. 보고가 없거나
        낡았으면(view가 비면) 통과시키지 않고, 실시간이라면서 등록 지도 ID를 대는 모순된 보고도 거부한다. 거짓 'LIVE' 보고 자체는
        서버가 알아낼 수 없다(게이트 쪽 검증 증거가 필요).\"\"\"""",
    """        \"\"\"[D8] 선택한 저장 지도가 없을 때의 상태. NONE은 **지금의** Central 보고가 현재 세션의 실시간 SLAM이라고 확인할 때뿐이다.

        신규 맵핑이 저장소 유무에 막히지 않도록 Registry를 보지 않는다(저장소 대조는 이동 임무의 live_map_navigation_block).
        거짓 'LIVE' 보고 자체는 서버가 알아낼 수 없다(게이트 쪽 검증 증거가 필요).\"\"\"""")
sub('map_apply.py', """        if status in ('REVOKED', 'REJECTED'):
            return state('REGISTRY_MAP_REVOKED')
""", """        if status in ('REVOKED', 'REJECTED'):
            return state('REGISTRY_MAP_REVOKED')
        if status != 'VERIFIED':
            return state('MAP_UNVERIFIED')                 # UNVERIFIED는 등록·조회·표시만: 선택 기록이 남아 있어도 쓰지 않는다
        if row['pgm_sha256'][:16] != rec.get('central_map_version'):
            return state('REGISTRY_MAP_CHANGED')
        if self.map_environment(robot_id) == 'real' and self._map_verification_scope(mvid) != FIELD_SCOPE:
            return state('MAP_VERIFICATION_NOT_FIELD')
""")
sub('map_apply.py', """        # [D8] 적용과 위치추정 확인(위치추정 시험)은 UNVERIFIED 지도로도 할 수 있지만, 주행 승인(arm·임무)은 VERIFIED만 연다.
        if status != 'VERIFIED':
            return state('MAP_UNVERIFIED')
""", "")
sub('map_apply.py', """            if row['verification_status'] in ('REVOKED', 'REJECTED'):
                return 'REGISTRY_MAP_REVOKED'
            return None if row['verification_status'] == 'VERIFIED' else 'MAP_UNVERIFIED'""",
    """            if row['verification_status'] in ('REVOKED', 'REJECTED'):
                return 'REGISTRY_MAP_REVOKED'
            if row['verification_status'] != 'VERIFIED':
                return 'MAP_UNVERIFIED'
            if row['pgm_sha256'][:16] != rec.get('central_map_version'):
                return 'REGISTRY_MAP_CHANGED'
            if self.map_environment(robot_id) == 'real' and self._map_verification_scope(mvid) != FIELD_SCOPE:
                return 'MAP_VERIFICATION_NOT_FIELD'
            return None""")
cut('map_apply.py', """    def saved_map_block(self, robot_id):""", """    def _central_map_instructions(self, rec):""",
    """    def motion_map_block(self, robot_id):
        \"\"\"arm·맵핑 시작·재개의 지도 조건(None=통과). 저장 지도를 쓰지 않는 신규 맵핑은 저장소 유무로 막지 않는다.\"\"\"
        if self.map_stop_pending(robot_id):
            return 'SAVED_MAP_STOP_UNCONFIRMED'
        state = self.central_map_view(robot_id)['state']
        invalid = self.map_invalid_reason(robot_id)
        if state in ('NONE', 'READY') and invalid is None:
            return None
        return 'SAVED_MAP_' + (invalid if state in ('NONE', 'READY') else state)

    def saved_map_block(self, robot_id):
        \"\"\"이동 임무(웹·RMF·guide)의 지도 조건. motion_map_block에 더해, 선택이 없으면 실시간 지도 임무인지 저장소와 대조한다.\"\"\"
        block = self.motion_map_block(robot_id)
        if block or self.central_map_selection(robot_id):
            return block
        return self.live_map_navigation_block(robot_id)

    def live_map_navigation_block(self, robot_id):
        \"\"\"등록 지도를 실시간 지도라고 보고한 것이면 거부. 연결됐던 저장소가 사라지거나 조회가 실패해도 이동 임무는 거부한다.\"\"\"
        if self.map_registry_lost():
            return 'SAVED_MAP_REGISTRY_UNAVAILABLE'
        if self.map_registry is None:
            return None
        try:
            registered = self._map_row(runtime_view(self.robots[robot_id]).get('map_id')) is not None
        except Exception:                                  # noqa: BLE001
            return 'SAVED_MAP_REGISTRY_UNAVAILABLE'
        return 'SAVED_MAP_LIVE_MAP_UNCONFIRMED' if registered else None

""")
sub('map_apply.py', """            row = self._map_row(mvid)
            rec = {'map_version_id': mvid,""", """            problem = self.saved_map_driving_problem(mvid, self.map_environment(robot_id) != 'sim')
            if problem:      # [D8] UNVERIFIED는 등록·조회·표시만. 위치추정 시험용 선택도 열지 않는다
                code = 'map_verification_not_field' if problem == 'MAP_VERIFICATION_NOT_FIELD' else 'map_not_verified'
                raise ApiError(409, code, f'저장 지도 선택 거부({problem})')
            row = self._map_row(mvid)
            rec = {'map_version_id': mvid,""")
sub('map_apply.py', """from .distributed import runtime_view
""", """from .distributed import runtime_view
from .safety import FIELD_SCOPE, NON_REAL_PROFILES
""")
sub('map_apply.py', """class MapApplyMixin:
""", """class MapApplyMixin:
    def map_environment(self, robot_id):
        \"\"\"'sim' | 'real' | None(Central 보고가 지금 없음). 보고가 있는데 프로파일이 없거나 모르는 값이면 'real'.\"\"\"
        r = self.robots.get(robot_id)
        if not r or runtime_view(r).get('central') != 'ONLINE':
            return None
        central = ((r.get('state') or {}).get('distributed') or {}).get('central') or {}
        gate = central.get('goal_gate') if isinstance(central.get('goal_gate'), dict) else {}
        profile = gate.get('safety_profile') if isinstance(gate.get('safety_profile'), dict) else {}
        return 'sim' if profile.get('profile') in NON_REAL_PROFILES else 'real'

""")

# ---------------------------------------------------------------- distributed_gate.py
sub('distributed_gate.py', """                      'REGISTRY_MAP_QUARANTINED', 'REGISTRY_MAP_REVOKED', 'MAP_UNVERIFIED', 'CONTENT_MISMATCH')""",
    """                      'REGISTRY_MAP_QUARANTINED', 'REGISTRY_MAP_REVOKED', 'MAP_UNVERIFIED', 'REGISTRY_MAP_CHANGED',
                      'MAP_VERIFICATION_NOT_FIELD', 'CONTENT_MISMATCH')""")
sub('distributed_gate.py', """        return self.saved_map_block(robot_id)          # 선택이 없어도 실시간 지도가 확인돼야 한다""",
    """        return self.motion_map_block(robot_id)         # 선택이 없으면 실시간 지도 보고만 확인(신규 맵핑은 저장소 무관)""")
sub('distributed_gate.py', """        if op in OPENING_DRIVE_OPS:
            unresolved = self.unresolved_block(robot_id)
            if unresolved:
                return unresolved""", """        if op == 'confirm_localization':
            invalid = self.map_invalid_reason(robot_id)
            if invalid:
                return 'SAVED_MAP_' + invalid
        if op in OPENING_DRIVE_OPS:
            unresolved = self.unresolved_block(robot_id)
            if unresolved:
                return unresolved""")
sub('distributed_gate.py', """            if op in OPENING_DRIVE_OPS:
                unresolved = self.unresolved_block(robot_id)""", """            if op == 'confirm_localization':          # [D8] 쓸 수 없는 저장 지도의 위치 확정은 받지 않는다
                invalid = self.map_invalid_reason(robot_id)
                if invalid:
                    raise ApiError(409, 'saved_map_not_ready', 'BLOCKED: SAVED_MAP_' + invalid)
            if op in OPENING_DRIVE_OPS:
                unresolved = self.unresolved_block(robot_id)""")

# ---------------------------------------------------------------- 화면(표시만, 차단 장치 아님)
sub('static/distributed_ops_panel.js', """    MAP_UNVERIFIED: '지도 적용·위치추정 확인됨 · 검증되지 않은 지도(이동 차단)',""",
    """    MAP_UNVERIFIED: '검증되지 않은 지도(이동 차단) · 등록·조회·표시만 가능',
    MAP_VERIFICATION_NOT_FIELD: '실차에서 쓸 수 없는 검증 근거(시험·시뮬 자료) · 이동 차단',
    REGISTRY_MAP_CHANGED: '선택한 지도와 등록 파일 해시가 다름(이동 차단) · 다시 선택 필요',""")
sub('static/distributed_ops_panel.js', """    ['SAVED_MAP_MAP_UNVERIFIED', '검증되지 않은 지도입니다 · 위치추정 시험만 가능하며 주행은 검증(VERIFIED) 뒤에만 엽니다'],""",
    """    ['SAVED_MAP_MAP_UNVERIFIED', '검증되지 않은 지도입니다 · 등록·조회·표시만 가능하며 주행은 검증(VERIFIED) 뒤에만 엽니다'],
    ['SAVED_MAP_MAP_VERIFICATION_NOT_FIELD', '시험·시뮬 검증 자료는 실차 주행에 쓸 수 없습니다'],""")
sub('static/distributed_ops_panel.js', """    const matched = ['READY', 'LOCALIZATION_UNCONFIRMED', 'MAP_UNVERIFIED'];                     // 적용(이름·버전·격자)이 확인된 상태""",
    """    const matched = ['READY', 'LOCALIZATION_UNCONFIRMED'];                                       // 적용(이름·버전·격자)이 확인된 상태""")
sub('static/distributed_ops_panel.js', """    const applied = { READY: '확인됨(이름·버전·격자 일치)', LOCALIZATION_UNCONFIRMED: '확인됨(이름·버전·격자 일치)', MAP_UNVERIFIED: '확인됨(이름·버전·격자 일치)',""",
    """    const applied = { READY: '확인됨(이름·버전·격자 일치)', LOCALIZATION_UNCONFIRMED: '확인됨(이름·버전·격자 일치)',""")
sub('static/distributed_ops_panel.js', """        ok: d.localization === 'CONFIRMED' && (state === 'READY' || state === 'MAP_UNVERIFIED' || state === 'NONE') },""",
    """        ok: d.localization === 'CONFIRMED' && (state === 'READY' || state === 'NONE') },""")
print('user policy edits applied')
