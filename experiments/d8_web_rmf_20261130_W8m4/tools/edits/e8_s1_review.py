"""[D8 S1] Claude-03 검토 반영: 런타임 Registry 상실, 주행 중 무효화의 독립 판정, 조회 예외가 정지 처리를 막지 않기,
정지 미확인 래치, 실시간 지도 보고의 일관성, Agent의 map.live 타입."""
import sys
from pathlib import Path

FC = Path(sys.argv[1])
S = FC / 'server/fleet_server'


def sub(path, old, new):
    p = path if isinstance(path, Path) else S / path
    text = p.read_text()
    assert text.count(old) == 1, (p.name, text.count(old), old[:90])
    p.write_text(text.replace(old, new))


# 1) Registry가 한 번 연결된 뒤 사라지면 구분한다
sub('service.py', """class Fleet(DistributedGate, GuideMixin, ReadinessMixin, GateResetMixin, NavigationMixin, OperatingModeMixin, MapSaveMixin, MappingMixin, SafetyMixin, RecoveryMixin, OwnershipMixin):
    def __init__(self, db, cfg):""", """class Fleet(DistributedGate, GuideMixin, ReadinessMixin, GateResetMixin, NavigationMixin, OperatingModeMixin, MapSaveMixin, MappingMixin, SafetyMixin, RecoveryMixin, OwnershipMixin):
    _map_registry, _map_registry_attached = None, False

    @property
    def map_registry(self):
        return self._map_registry

    @map_registry.setter
    def map_registry(self, value):
        if value is not None:
            self._map_registry_attached = True
        self._map_registry = value

    def map_registry_lost(self):
        \"\"\"[D8] 한 번 연결된 Map Registry가 실행 중에 사라진 상태. 처음부터 없는 구성과 구분하며, 사라지면 지도 판정을 통과시키지 않는다.\"\"\"
        return self._map_registry_attached and self._map_registry is None

    def __init__(self, db, cfg):""")

sub('safety.py', """        # [D8] Agent가 불러올 때 받은 map_verified는 그 뒤의 폐기·거부를 모른다.""", """        if self.map_registry_lost():
            return self._sc_fail(robot_id, 'MAP_REGISTRY_LOST')
        # [D8] Agent가 불러올 때 받은 map_verified는 그 뒤의 폐기·거부를 모른다.""")

# 2) 지도 판정
sub('map_apply.py', """    def central_map_view(self, robot_id):
        \"\"\"선택·적용·위치추정 상태. 매번 지금의 보고에서 계산하며 '적용됨'을 저장하지 않는다.\"\"\"
        rec = self.central_map_selection(robot_id)""", """    def central_map_view(self, robot_id):
        \"\"\"선택·적용·위치추정 상태. 매번 지금의 보고에서 계산하며 '적용됨'을 저장하지 않는다.

        [D8] 판정 중의 어떤 예외도 통과가 아니며, 상태 보고 처리(취소·disarm 요청)를 중단시키지 않는다.\"\"\"
        try:
            return self._central_map_view(robot_id)
        except Exception as e:                                     # noqa: BLE001 — 실패는 차단 상태로 돌린다
            self._guide_warn('central_map_view', 'map status evaluation failed: %s' % type(e).__name__)
            return {'state': 'REGISTRY_UNAVAILABLE', 'selected': None, 'differences': [],
                    'central': {'map_id': None, 'map_version': None, 'localization': None, 'content_sha256': None, 'identity_sha256': None}}

    def map_invalid_reason(self, robot_id):
        \"\"\"[D8] 지금 이 지도를 주행에 쓸 수 없다고 **확인된** 사유(없으면 None).

        적용·격자·위치추정 확인 순서와 무관하게 판정한다. 검증을 잃으면서 위치추정도 끊기면 상태 이름은 LOCALIZATION_UNCONFIRMED가
        되지만, 진행 임무의 취소와 disarm은 여기의 사유로 요청한다.\"\"\"
        try:
            rec = self.central_map_selection(robot_id)
            if rec is None:
                r = self.robots.get(robot_id)
                return 'SELECTION_REQUIRED' if r and runtime_view(r).get('slam') == 'SAVED_MAP' else None
            if rec.get('invalid'):
                return 'SELECTION_RECORD_INVALID'
            mvid = rec['map_version_id']
            if self.map_registry is None:
                return 'REGISTRY_UNAVAILABLE'
            row = self._map_row(mvid)
            if row is None or not self._map_integrity_ok(mvid):
                return 'REGISTRY_MAP_INTEGRITY_FAILED'
            if self._map_quarantined(mvid) is not False:
                return 'REGISTRY_MAP_QUARANTINED'
            if row['verification_status'] in ('REVOKED', 'REJECTED'):
                return 'REGISTRY_MAP_REVOKED'
            return None if row['verification_status'] == 'VERIFIED' else 'MAP_UNVERIFIED'
        except Exception as e:                                     # noqa: BLE001
            self._guide_warn('map_invalid_reason', 'map validity lookup failed: %s' % type(e).__name__)
            return 'REGISTRY_UNAVAILABLE'

    def _central_map_view(self, robot_id):
        rec = self.central_map_selection(robot_id)""")
sub('map_apply.py', """        mode = view.get('slam')
        if mode == 'SAVED_MAP':
            return 'SELECTION_REQUIRED'
        if mode != 'LIVE':
            return 'LIVE_MAP_UNCONFIRMED'
        try:""", """        mode = view.get('slam')
        if mode == 'SAVED_MAP':
            return 'SELECTION_REQUIRED'
        if self.map_registry_lost():
            return 'REGISTRY_UNAVAILABLE'
        # 게이트가 실시간 지도에 붙이는 이름·버전은 현재 Central 세션에서 나온다. 모드 보고와 함께 이것까지 맞아야 한다
        # (이전 세션의 지도, 저장 지도 이름을 단 'LIVE' 보고를 거부한다. 이름만으로 허용하지는 않는다).
        session = view.get('central_session')
        if (mode != 'LIVE' or not isinstance(session, str) or view.get('map_version') != 'live'
                or view.get('map_id') != 'slam-' + session[:12]):
            return 'LIVE_MAP_UNCONFIRMED'
        try:""")
sub('map_apply.py', """        \"\"\"저장 지도를 선택했는데 적용·위치추정이 확인되지 않은 사유(없으면 None).\"\"\"
        state = self.central_map_view(robot_id)['state']
        return None if state in ('NONE', 'READY') else 'SAVED_MAP_' + state""", """        \"\"\"지도 때문에 주행을 열 수 없는 사유(없으면 None). NONE·READY이고 확인된 무효 사유와 미확인 정지가 없을 때만 통과.\"\"\"
        if self.map_stop_pending(robot_id):
            return 'SAVED_MAP_STOP_UNCONFIRMED'
        state = self.central_map_view(robot_id)['state']
        invalid = self.map_invalid_reason(robot_id)
        if state in ('NONE', 'READY') and invalid is None:
            return None
        return 'SAVED_MAP_' + (invalid if state in ('NONE', 'READY') else state)""")

# 3) 취소·disarm·정지 확인
sub('distributed_gate.py', """            saved_map = None if central_map['state'] in ('NONE', 'READY') else 'SAVED_MAP_' + central_map['state']""",
    """            saved_map = self.saved_map_block(r['robot_id'])""")
start_marker = "    def disarm_for_invalid_map(self, robot_id):"
end_marker = "    def request_distributed_op(self, robot_id, principal, body):"
text = (S / 'distributed_gate.py').read_text()
i, j = text.index(start_marker), text.index(end_marker)
new_disarm = """    @staticmethod
    def _map_stop_key(robot_id):
        return 'map_stop_pending:' + robot_id

    def map_stop_pending(self, robot_id):
        \"\"\"[D8] 지도 무효화로 disarm을 요청했고, 게이트의 현재 보고가 승인 해제를 아직 확인하지 않은 상태.\"\"\"
        return bool(self.db.one('SELECT 1 AS x FROM meta WHERE k=?', (self._map_stop_key(robot_id),)))

    def disarm_for_invalid_map(self, robot_id):
        \"\"\"[D8] 주행 승인이 남은 채 지도가 쓸 수 없게 되면(검증 폐기·거부·격리·변조·선택 해제) 정지 방향 disarm을 요청한다.

        요청이나 접수는 정지 확인이 아니다. 지금의 Central 보고가 armed=False일 때까지 미확인으로 남겨 새 arm·임무를 막고,
        앞 disarm의 결과가 나온 뒤에도 승인이 남아 있으면 다시 요청한다. 지도가 다시 VERIFIED가 돼도 자동 arm은 없다.\"\"\"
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

"""
(S / 'distributed_gate.py').write_text(text[:i] + new_disarm + text[j:])
sub('distributed_gate.py', """        self.disarm_for_invalid_map(robot_id)
        session = runtime_view(self.robots[robot_id])['central_session']""", """        session = runtime_view(self.robots[robot_id])['central_session']
        invalid_map = self.map_invalid_reason(robot_id)""")
sub('distributed_gate.py', """            wrong_map = not lost and not mapping and self.central_map_view(robot_id)['state'] in MAP_WRONG_STATES""",
    """            wrong_map = not lost and not mapping and (invalid_map is not None
                                                     or self.central_map_view(robot_id)['state'] in MAP_WRONG_STATES)""")
sub('distributed_gate.py', """                # 앞선 취소의 결과가 없는데 목표가 아직 추적 중이면 간격 제한 안에서 다시 요청한다.
                self.cancel_mission(m['mission_id'], who)
""", """                # 앞선 취소의 결과가 없는데 목표가 아직 추적 중이면 간격 제한 안에서 다시 요청한다.
                self.cancel_mission(m['mission_id'], who)
        try:                                       # 임무 취소를 먼저 요청한다. disarm 쪽의 실패가 취소를 막지 않는다.
            self.disarm_for_invalid_map(robot_id)
        except Exception as e:                     # noqa: BLE001 — 기록하고 다음 보고에서 다시 시도한다
            self._guide_warn('map_disarm', 'disarm request for invalid map failed: %s' % type(e).__name__)
""")

sub('static/distributed_ops_panel.js', """    ['SAVED_MAP_LIVE_MAP_UNCONFIRMED', '실시간 지도라는 Central 보고가 확인되지 않았습니다'],""",
    """    ['SAVED_MAP_LIVE_MAP_UNCONFIRMED', '실시간 지도라는 Central 보고가 확인되지 않았습니다'],
    ['SAVED_MAP_STOP_UNCONFIRMED', '지도 무효화 뒤 정지(승인 해제)가 확인되지 않았습니다 · 새 승인과 이동을 막습니다'],""")

# 4) Agent: live는 참/거짓일 때만 해석한다
sub(FC / 'agent/limo_robot_agent/limo_robot_agent/distributed_adapter.py',
    """                                 'slam': 'LIVE' if m.get('live') else ('SAVED_MAP' if m else None), 'amcl': loc.get('reason'),""",
    """                                 # [D8] live는 불리언일 때만 해석한다. 'false' 같은 값이 실시간 지도로 읽히지 않게 한다.
                                 'slam': {True: 'LIVE', False: 'SAVED_MAP'}.get(m['live']) if type(m.get('live')) is bool else None,
                                 'amcl': loc.get('reason'),""")
print('s1 review edits applied')
