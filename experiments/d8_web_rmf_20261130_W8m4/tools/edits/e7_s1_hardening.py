"""[D8 S1] Claude-03 접수 조건 반영: 지도 판정은 허용 목록(확인된 것만 통과), 실시간 지도는 Central 보고로 확인,
검증 상실 시 정지 방향(disarm) 요청, 단일 구성도 Registry의 지금 상태로 판정."""
import sys
from pathlib import Path

S = Path(sys.argv[1]) / 'server/fleet_server'


def sub(name, old, new):
    p = S / name
    text = p.read_text()
    assert text.count(old) == 1, (name, text.count(old), old[:90])
    p.write_text(text.replace(old, new))


sub('map_apply.py', """        if rec is None:
            # [D8] Central이 저장 지도(AMCL) 모드를 보고하는데 선택 기록이 없으면, 어떤 등록 지도인지도 검증 상태도 알 수 없다.
            return dict(out, state='SELECTION_REQUIRED') if view.get('slam') == 'SAVED_MAP' else out
""", """        if rec is None:
            return dict(out, state=self._unselected_map_state(view))
""")
sub('map_apply.py', """        mvid = rec['map_version_id']
        if self.map_registry is None or self._map_row(mvid) is None or not self._map_integrity_ok(mvid):
            return state('REGISTRY_MAP_INTEGRITY_FAILED')
        if self._map_quarantined(mvid) is not False:
            return state('REGISTRY_MAP_QUARANTINED')
        # [D8] 검증 상태는 선택 시점의 사본이 아니라 지금의 Registry 값으로 판정한다(선택 뒤 폐기·거부 반영).
        status = self._map_row(mvid)['verification_status']
        out['selected']['current_verification_status'] = status
""", """        mvid = rec['map_version_id']
        # [D8] 검증 상태는 선택 시점의 사본이 아니라 지금의 Registry 값으로 판정한다(선택 뒤 폐기·거부 반영). 조회 실패는 통과가 아니다.
        try:
            row = self._map_row(mvid) if self.map_registry is not None else None
        except Exception:
            return state('REGISTRY_UNAVAILABLE')
        if row is None or not self._map_integrity_ok(mvid):
            return state('REGISTRY_MAP_INTEGRITY_FAILED')
        if self._map_quarantined(mvid) is not False:
            return state('REGISTRY_MAP_QUARANTINED')
        status = row['verification_status']
        out['selected']['current_verification_status'] = status
""")
sub('map_apply.py', """            return state('SELECTED_NOT_APPLIED')
        if not current:""", """            return state('SELECTED_NOT_APPLIED')
        if view.get('slam') != 'SAVED_MAP':
            return state('APPLIED_MODE_UNCONFIRMED')       # 이름이 같아도 저장 지도 모드라는 Central 보고가 없으면 적용이 아니다
        if not current:""")
sub('map_apply.py', """    def _registry_location(self, map_version_id):""", """    def _unselected_map_state(self, view):
        \"\"\"[D8] 선택한 저장 지도가 없을 때의 상태. NONE(지도 검사 통과)은 **지금의** Central 보고가 실시간 SLAM이라고 확인할 때뿐이다.

        판정 근거는 게이트가 낸 지도의 live 값(Agent가 'LIVE'/'SAVED_MAP'으로 옮김)이며 지도 이름으로 추측하지 않는다. 보고가 없거나
        낡았으면(view가 비면) 통과시키지 않고, 실시간이라면서 등록 지도 ID를 대는 모순된 보고도 거부한다. 거짓 'LIVE' 보고 자체는
        서버가 알아낼 수 없다(게이트 쪽 검증 증거가 필요).\"\"\"
        mode = view.get('slam')
        if mode == 'SAVED_MAP':
            return 'SELECTION_REQUIRED'
        if mode != 'LIVE':
            return 'LIVE_MAP_UNCONFIRMED'
        try:
            registered = self.map_registry is not None and self._map_row(view.get('map_id')) is not None
        except Exception:
            return 'REGISTRY_UNAVAILABLE'
        return 'LIVE_MAP_UNCONFIRMED' if registered else 'NONE'

    def _registry_location(self, map_version_id):""")
sub('distributed_gate.py', """MAP_WRONG_STATES = ('SELECTION_RECORD_INVALID', 'SELECTION_REQUIRED', 'REGISTRY_MAP_INTEGRITY_FAILED', 'REGISTRY_MAP_QUARANTINED',
                    'REGISTRY_MAP_REVOKED', 'MAP_UNVERIFIED', 'SELECTED_NOT_APPLIED', 'CONTENT_MISMATCH')""",
    """# MAP_INVALID: 지도 자체를 주행에 쓸 수 없다고 확인된 상태. 진행 임무를 취소하고, 승인(arm)이 남아 있으면 disarm도 요청한다.
MAP_INVALID_STATES = ('SELECTION_RECORD_INVALID', 'SELECTION_REQUIRED', 'REGISTRY_UNAVAILABLE', 'REGISTRY_MAP_INTEGRITY_FAILED',
                      'REGISTRY_MAP_QUARANTINED', 'REGISTRY_MAP_REVOKED', 'MAP_UNVERIFIED', 'CONTENT_MISMATCH')
# 적용이 어긋난 상태는 진행 임무만 취소한다. 보고가 잠깐 없는 LIVE_MAP_UNCONFIRMED는 새 승인만 막는다(게이트가 자체 판정).
MAP_WRONG_STATES = MAP_INVALID_STATES + ('SELECTED_NOT_APPLIED', 'APPLIED_MODE_UNCONFIRMED')""")
sub('distributed_gate.py', """        if op in OPENING_MAPPING_OPS:
            return 'SAVED_MAP_SELECTED' if self.central_map_selection(robot_id) else None
        return self.saved_map_block(robot_id)""", """        if op in OPENING_MAPPING_OPS and self.central_map_selection(robot_id):
            return 'SAVED_MAP_SELECTED'
        return self.saved_map_block(robot_id)          # 선택이 없어도 실시간 지도가 확인돼야 한다""")
sub('distributed_gate.py', """            if self.cancel_view(m)""" if False else """    def request_distributed_op(self, robot_id, principal, body):""",
    """    def disarm_for_invalid_map(self, robot_id):
        \"\"\"[D8] 주행 승인이 남은 채 지도가 쓸 수 없게 되면(검증 폐기·거부·격리·변조·선택 해제) 정지 방향 disarm을 요청한다.

        앞 disarm의 결과가 나오기 전에는 다시 만들지 않는다. 지도가 다시 VERIFIED가 돼도 arm은 운영자가 새로 해야 한다.\"\"\"
        r = self.robots.get(robot_id)
        view = runtime_view(r) if r else {}
        if view.get('central') != 'ONLINE':
            return
        central = ((r.get('state') or {}).get('distributed') or {}).get('central') or {}
        gate = central.get('goal_gate') if isinstance(central.get('goal_gate'), dict) else {}
        if gate.get('armed') is not True:
            return
        state = self.central_map_view(robot_id)['state']
        if state not in MAP_INVALID_STATES or 'disarm' in self.pending_distributed_ops(robot_id):
            return
        now = time.time()
        cid = 'c_' + uuid.uuid4().hex[:12]
        payload = {'op': 'disarm', 'name': '', 'central_session': view['central_session'], 'map_id': view['map_id'],
                   'operator': 'server:map-invalid', 'lease_epoch': None}
        self.db.x('INSERT INTO commands(command_id,robot_id,mission_id,type,payload_json,status,seq,created_at,expires_at) VALUES(?,?,?,?,?,?,?,?,?)',
                  (cid, robot_id, None, 'distributed_op', json.dumps(payload), 'PENDING', self.db.next_seq('cmd_seq'), now, now + 10.0))
        self.db.event('map_invalid_disarm', 'saved map unusable (%s): disarm requested' % state, robot_id, level='warning')

    def request_distributed_op(self, robot_id, principal, body):""")
sub('distributed_gate.py', """    def check_distributed_missions(self, robot_id):
        \"\"\"상태 보고마다: Lease를 잃은 진행 임무는 취소를 요청한다(취소 접수 ≠ 실제 종료, 종료는 게이트 결과로만 반영).\"\"\"
""", """    def check_distributed_missions(self, robot_id):
        \"\"\"상태 보고마다: Lease를 잃은 진행 임무는 취소를 요청한다(취소 접수 ≠ 실제 종료, 종료는 게이트 결과로만 반영).\"\"\"
        self.disarm_for_invalid_map(robot_id)
""")
sub('safety.py', """        # [D8] Agent가 불러올 때 받은 map_verified는 그 뒤의 폐기·거부를 모른다. Registry에 있는 지도면 지금 상태를 다시 본다.
        registry = getattr(self, 'map_registry', None)
        if registry is not None:
            row = registry.one('SELECT verification_status FROM map_versions WHERE map_version_id=?', (mv,))
            if row is not None and row['verification_status'] != 'VERIFIED':
                return self._sc_fail(robot_id, 'MAP_NOT_VERIFIED_IN_REGISTRY')
""", """        # [D8] Agent가 불러올 때 받은 map_verified는 그 뒤의 폐기·거부를 모른다. Registry가 연결돼 있으면 지금 상태가 VERIFIED이고
        # 격리되지 않았다고 확인될 때만 통과한다(없음·조회 실패는 거부). Registry가 없는 구성은 Agent 보고만 쓰는 기존 동작이다.
        if getattr(self, 'map_registry', None) is not None:
            try:
                row = self._map_row(mv)
            except Exception:
                return self._sc_fail(robot_id, 'MAP_STATUS_UNKNOWN')
            if row is None or row['verification_status'] != 'VERIFIED':
                return self._sc_fail(robot_id, 'MAP_NOT_VERIFIED_IN_REGISTRY')
            if self._map_quarantined(mv) is not False:
                return self._sc_fail(robot_id, 'MAP_QUARANTINED_OR_UNKNOWN')
""")
sub('static/distributed_ops_panel.js', """    SELECTION_REQUIRED: 'Central이 저장 지도 모드인데 선택 기록 없음(이동 차단) · 등록 지도 선택 필요',""",
    """    SELECTION_REQUIRED: 'Central이 저장 지도 모드인데 선택 기록 없음(이동 차단) · 등록 지도 선택 필요',
    LIVE_MAP_UNCONFIRMED: '저장 지도 선택 없음 · 실시간 지도 보고 미확인(이동 차단)',
    APPLIED_MODE_UNCONFIRMED: '선택한 지도 이름 일치 · 저장 지도 모드 보고 없음(이동 차단)',
    REGISTRY_UNAVAILABLE: '지도 등록 정보를 조회할 수 없음(이동 차단)',""")
sub('static/distributed_ops_panel.js', """        if (op !== 'arm' && saved && saved !== 'NONE') reasons.push('저장 지도 선택 해제 필요');""",
    """        if (op !== 'arm' && saved && saved !== 'NONE') reasons.push(d.central_map.selected ? '저장 지도 선택 해제 필요' : '지도 상태 미확인: ' + saved);""")
sub('static/distributed_ops_panel.js', """    ['SAVED_MAP_SELECTION_REQUIRED', 'Central이 저장 지도 모드인데 등록 지도 선택 기록이 없습니다 · 지도를 선택하세요'],""",
    """    ['SAVED_MAP_SELECTION_REQUIRED', 'Central이 저장 지도 모드인데 등록 지도 선택 기록이 없습니다 · 지도를 선택하세요'],
    ['SAVED_MAP_LIVE_MAP_UNCONFIRMED', '실시간 지도라는 Central 보고가 확인되지 않았습니다'],""")
print('s1 hardening applied')
