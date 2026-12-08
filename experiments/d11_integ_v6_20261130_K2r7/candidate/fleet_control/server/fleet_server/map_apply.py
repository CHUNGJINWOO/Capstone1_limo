"""저장 지도 선택과 'Central에 실제로 적용됐는가' 판정(분산 구성). 서버는 지도를 로드하지 않는다.

흐름(학습용)
1. 관리자가 Registry의 지도 버전을 선택한다 → 상태 SELECTED_NOT_APPLIED. 선택은 요청 기록일 뿐 적용이 아니다.
2. Central 운영자가 응답의 launch 인자(map_yaml·map_id·map_version)로 저장 지도 모드를 다시 시작한다(서버·웹은 ROS를 재시작하지 않는다).
3. Central이 보고한 지도 이름·버전이 같고, Agent가 올린 격자(그 이름에 묶인 그림)의 크기·해상도·원점·좌표계·칸 내용이
   Registry 파일과 같아야 '지도 적용 확인'이다. 게이트의 위치추정 확정까지 확인되면 READY.
READY가 아니면 이동 임무와 arm을 받지 않는다. 선택 해제는 관리자의 명시적 요청으로만 한다.
"""
import hashlib
import json
import struct
import time
import zlib

from .distributed import runtime_view
from .safety import NON_REAL_PROFILES
from .map_identity import differences, from_pgm, identity_digest
from .map_registry import parse_pgm_p5, parse_ros_map_yaml

MAX_CELLS = 4_000_000          # 순수 파이썬 PNG 복원의 CPU 상한(2000x2000)
FREE_THRESH_MAX = 50 / 255     # d5_central.launch.py와 같은 기준: 이보다 크면 미탐색(회색 205)이 자유 공간으로 읽힌다


def decode_gray_png(data, max_cells=MAX_CELLS):
    """8비트 회색조·비인터레이스 PNG → (width, height, bytes). Agent의 grid_png가 만드는 형식만 받는다."""
    if data[:8] != b'\x89PNG\r\n\x1a\n':
        raise ValueError('not a PNG')
    at, header, body = 8, None, []
    while at + 8 <= len(data):
        length, kind = struct.unpack('>I4s', data[at:at + 8])
        payload = data[at + 8:at + 8 + length]
        if len(payload) != length:
            raise ValueError('truncated PNG')
        if kind == b'IHDR':
            header = struct.unpack('>IIBBBBB', payload)
        elif kind == b'IDAT':
            body.append(payload)
        elif kind == b'IEND':
            break
        at += 12 + length
    if header is None:
        raise ValueError('PNG header missing')
    width, height, depth, color, _, _, interlace = header
    if (depth, color, interlace) != (8, 0, 0) or not 0 < width * height <= max_cells:
        raise ValueError('unsupported PNG layout or size')
    need = (width + 1) * height
    inflater = zlib.decompressobj()
    raw = inflater.decompress(b''.join(body), need + 1)
    if len(raw) != need:
        raise ValueError('PNG pixel data size mismatch')
    out = bytearray(width * height)
    previous = bytes(width)
    for row in range(height):
        start = row * (width + 1)
        mode, line = raw[start], bytearray(raw[start + 1:start + 1 + width])
        if mode == 1:                                   # Sub
            for i in range(1, width):
                line[i] = (line[i] + line[i - 1]) & 255
        elif mode == 2:                                 # Up
            for i in range(width):
                line[i] = (line[i] + previous[i]) & 255
        elif mode == 3:                                 # Average
            for i in range(width):
                line[i] = (line[i] + (((line[i - 1] if i else 0) + previous[i]) >> 1)) & 255
        elif mode == 4:                                 # Paeth
            for i in range(width):
                a, b, c = (line[i - 1] if i else 0), previous[i], (previous[i - 1] if i else 0)
                p = a + b - c
                pa, pb, pc = abs(p - a), abs(p - b), abs(p - c)
                line[i] = (line[i] + (a if pa <= pb and pa <= pc else (b if pb <= pc else c))) & 255
        elif mode != 0:
            raise ValueError('bad PNG filter')
        out[row * width:(row + 1) * width] = line
        previous = bytes(line)
    return width, height, bytes(out)


def uploaded_identity(png, meta):
    """Agent가 올린 지도 그림과 meta → map_identity 형식. 그림의 칸 값은 grid_png 규칙(0/128/255)이어야 한다."""
    width, height, pixels = decode_gray_png(png)
    if (width, height) != (meta.get('width'), meta.get('height')):
        raise ValueError('picture size differs from meta')
    if pixels.translate(None, bytes((0, 128, 255))):
        raise ValueError('unexpected cell value in map picture')
    # 그림은 이미 첫 행이 위쪽인 canonical 표현이다. from_pgm의 정규화(>=250 자유, 0 점유, 그 외 미탐색)는 이 값들을 보존한다.
    return from_pgm(pixels, width, height, meta.get('resolution'),
                    (meta.get('origin_x'), meta.get('origin_y'), meta.get('origin_yaw')), meta.get('frame_id'))


class MapApplyMixin:
    def map_environment(self, robot_id):
        """'sim' | 'real' | None(Central 보고가 지금 없음). 보고가 있는데 프로파일이 없거나 모르는 값이면 'real'."""
        r = self.robots.get(robot_id)
        if not r or runtime_view(r).get('central') != 'ONLINE':
            return None
        central = ((r.get('state') or {}).get('distributed') or {}).get('central') or {}
        gate = central.get('goal_gate') if isinstance(central.get('goal_gate'), dict) else {}
        profile = gate.get('safety_profile') if isinstance(gate.get('safety_profile'), dict) else {}
        return 'sim' if profile.get('profile') in NON_REAL_PROFILES else 'real'

    def map_scope_problem(self, robot_id, mvid):
        """이 로봇의 환경에 맞는 승인 근거(없으면 사유). 환경을 확인할 수 없으면 실차로 본다."""
        if self.map_environment(robot_id) == 'sim':
            return 'MAP_VERIFICATION_UNPROVEN' if self.map_proof_problem(mvid, 'SIMULATION') else None
        problem = self.map_proof_problem(mvid, 'REAL_SITE', robot_id)
        if problem == 'ROBOT_MISMATCH':
            return 'MAP_VERIFICATION_ROBOT_MISMATCH'
        return 'MAP_VERIFICATION_NOT_REAL_SITE' if problem else None

    @staticmethod
    def _central_map_key(robot_id):
        return 'central_map:' + robot_id

    def central_map_selection(self, robot_id):
        row = self.db.one('SELECT v FROM meta WHERE k=?', (self._central_map_key(robot_id),))
        if not row:
            return None
        try:
            rec = json.loads(row['v'])
            if isinstance(rec.get('map_version_id'), str) and isinstance(rec.get('expected'), dict):
                return rec
        except (ValueError, AttributeError):
            pass
        return {'map_version_id': None, 'expected': None, 'invalid': True}    # 기록이 깨졌으면 적용 확인 불가(차단 유지)

    def _central_grid_identity(self, robot_id):
        """(identity, bound(map_id, map_version)) 또는 (None, 사유). 그림이 바뀌지 않으면 다시 계산하지 않는다."""
        row = self.db.one('SELECT map_png, map_meta_json FROM robots WHERE robot_id=?', (robot_id,))
        if not row or not row['map_png']:
            return None, 'NO_CENTRAL_GRID'
        try:
            meta = json.loads(row['map_meta_json'] or '{}')
            key = (hashlib.sha256(row['map_png']).hexdigest(), row['map_meta_json'])
            cache = self.__dict__.setdefault('_central_grid_cache', {})
            if cache.get(robot_id, (None,))[0] != key:
                cache[robot_id] = (key, uploaded_identity(row['map_png'], meta))
            return cache[robot_id][1], (meta.get('bound_map_id'), meta.get('bound_map_version'))
        except (ValueError, TypeError, KeyError, zlib.error, struct.error):
            return None, 'CENTRAL_GRID_UNREADABLE'

    def central_map_view(self, robot_id):
        """선택·적용·위치추정 상태. 매번 지금의 보고에서 계산하며 '적용됨'을 저장하지 않는다.

        [D8] 판정 중의 어떤 예외도 통과가 아니며, 상태 보고 처리(취소·disarm 요청)를 중단시키지 않는다."""
        try:
            return self._central_map_view(robot_id)
        except Exception as e:                                     # noqa: BLE001 — 실패는 차단 상태로 돌린다
            self._guide_warn('central_map_view', 'map status evaluation failed: %s' % type(e).__name__)
            return {'state': 'REGISTRY_UNAVAILABLE', 'selected': None, 'differences': [],
                    'central': {'map_id': None, 'map_version': None, 'localization': None, 'content_sha256': None, 'identity_sha256': None}}

    def map_invalid_reason(self, robot_id):
        """[D8] 지금 이 지도를 주행에 쓸 수 없다고 **확인된** 사유(없으면 None).

        적용·격자·위치추정 확인 순서와 무관하게 판정한다. 검증을 잃으면서 위치추정도 끊기면 상태 이름은 LOCALIZATION_UNCONFIRMED가
        되지만, 진행 임무의 취소와 disarm은 여기의 사유로 요청한다."""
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
            if row['verification_status'] != 'VERIFIED':
                return 'MAP_UNVERIFIED'
            if row['pgm_sha256'][:16] != rec.get('central_map_version'):
                return 'REGISTRY_MAP_CHANGED'
            return self.map_scope_problem(robot_id, mvid)
        except Exception as e:                                     # noqa: BLE001
            self._guide_warn('map_invalid_reason', 'map validity lookup failed: %s' % type(e).__name__)
            return 'REGISTRY_UNAVAILABLE'

    def _central_map_view(self, robot_id):
        rec = self.central_map_selection(robot_id)
        r = self.robots.get(robot_id)
        view = runtime_view(r) if r else {}
        # 격자 비교는 파이썬 복원 비용이 있어 저장 지도를 선택한 경우에만 한다(실시간 맵핑의 지도 갱신마다 계산하지 않는다).
        identity, bound = self._central_grid_identity(robot_id) if r and rec else (None, 'NO_CENTRAL_GRID')
        current = bool(identity) and bound == (view.get('map_id'), view.get('map_version')) and None not in bound
        out = {'state': 'NONE', 'selected': None, 'differences': [],
               'central': {'map_id': view.get('map_id'), 'map_version': view.get('map_version'),
                           'localization': view.get('localization'),
                           'content_sha256': identity['content_sha256'] if current else None,
                           'identity_sha256': identity_digest(identity) if current else None}}
        if rec is None:
            return dict(out, state=self._unselected_map_state(view))
        out['selected'] = {k: rec.get(k) for k in ('map_version_id', 'central_map_id', 'central_map_version', 'selected_by',
                                                   'selected_at', 'verification_status')}
        # 선택한 등록 지도의 건물·층·구역. '선택 기록'의 위치이며 로봇이 그 층에 있다는 증거가 아니다(state를 함께 본다).
        out['location'] = None if rec.get('invalid') else self._registry_location(rec.get('map_version_id'))

        def state(name):
            out['state'] = name
            return out
        if rec.get('invalid'):
            return state('SELECTION_RECORD_INVALID')
        mvid = rec['map_version_id']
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
        if status in ('REVOKED', 'REJECTED'):
            return state('REGISTRY_MAP_REVOKED')
        if status != 'VERIFIED':
            return state('MAP_UNVERIFIED')                 # UNVERIFIED는 등록·조회·표시만: 선택 기록이 남아 있어도 쓰지 않는다
        if row['pgm_sha256'][:16] != rec.get('central_map_version'):
            return state('REGISTRY_MAP_CHANGED')
        unproven = self.map_scope_problem(robot_id, mvid)
        if unproven:
            return state(unproven)                     # 근거 없는 VERIFIED(상태만 바꾼 지도 포함)·실차인데 현장 승인 없음
        if (view.get('map_id'), view.get('map_version')) != (rec['central_map_id'], rec['central_map_version']):
            return state('SELECTED_NOT_APPLIED')
        if view.get('slam') != 'SAVED_MAP':
            return state('APPLIED_MODE_UNCONFIRMED')       # 이름이 같아도 저장 지도 모드라는 Central 보고가 없으면 적용이 아니다
        if not current:
            return state('APPLIED_GRID_NOT_RECEIVED')
        diff = differences(rec['expected'], identity)
        if diff:
            out['differences'] = diff
            return state('CONTENT_MISMATCH')
        if view.get('localization') != 'CONFIRMED':
            return state('LOCALIZATION_UNCONFIRMED')
        return state('READY')

    def _unselected_map_state(self, view):
        """[D8] 선택한 저장 지도가 없을 때의 상태. NONE은 **지금의** Central 보고가 현재 세션의 실시간 SLAM이라고 확인할 때뿐이다.

        신규 맵핑이 저장소 유무에 막히지 않도록 Registry를 보지 않는다(저장소 대조는 이동 임무의 live_map_navigation_block).
        거짓 'LIVE' 보고 자체는 서버가 알아낼 수 없다(게이트 쪽 검증 증거가 필요)."""
        mode = view.get('slam')
        if mode == 'SAVED_MAP':
            return 'SELECTION_REQUIRED'
        # 게이트가 실시간 지도에 붙이는 이름·버전은 현재 Central 세션에서 나온다. 모드 보고와 함께 이것까지 맞아야 한다
        # (이전 세션의 지도, 저장 지도 이름을 단 'LIVE' 보고를 거부한다. 이름만으로 허용하지는 않는다).
        session = view.get('central_session')
        if (mode != 'LIVE' or not isinstance(session, str) or view.get('map_version') != 'live'
                or view.get('map_id') != 'slam-' + session[:12]):
            return 'LIVE_MAP_UNCONFIRMED'
        return 'NONE'

    def _registry_location(self, map_version_id):
        """Map Registry에서 시설·건물·층·구역 이름을 읽는다(읽기 전용). 확인할 수 없으면 None."""
        reg = self.map_registry
        if reg is None or not isinstance(map_version_id, str):
            return None
        row = reg.one('SELECT f.floor_id, f.level_name, b.building_id, b.name AS building, c.facility_id, c.name AS facility '
                      'FROM map_versions v JOIN floors f ON f.floor_id=v.floor_id JOIN buildings b ON b.building_id=f.building_id '
                      'JOIN facilities c ON c.facility_id=b.facility_id WHERE v.map_version_id=?', (map_version_id,))
        if not row:
            return None
        area = reg.one('SELECT a.area_id, a.name AS area, a.coverage FROM map_version_areas l JOIN map_areas a ON a.area_id=l.area_id '
                       'WHERE l.map_version_id=?', (map_version_id,))
        out = dict(row)
        out.update(dict(area) if area else {'area_id': None, 'area': None, 'coverage': None})
        return out

    def motion_map_block(self, robot_id):
        """arm·맵핑 시작·재개의 지도 조건(None=통과). 저장 지도를 쓰지 않는 신규 맵핑은 저장소 유무로 막지 않는다."""
        if self.map_stop_pending(robot_id):
            return 'SAVED_MAP_STOP_UNCONFIRMED'
        state = self.central_map_view(robot_id)['state']
        invalid = self.map_invalid_reason(robot_id)
        if state in ('NONE', 'READY') and invalid is None:
            if state == 'READY':                       # 선택한 저장 지도: 게이트 확인 없이는 arm·주행을 열지 않는다
                permit = self.gate_map_permit_problem(robot_id)
                return 'SAVED_MAP_' + permit if permit else None
            return None
        return 'SAVED_MAP_' + (invalid if state in ('NONE', 'READY') else state)

    def map_permit_for(self, robot_id):
        """[D12] 지금 선택한 저장 지도의 게이트 허가(arm 요청에 싣는 값). 선택이 없으면 None. 클라이언트 값은 쓰지 않는다."""
        rec = self.central_map_selection(robot_id)
        if not rec or rec.get('invalid'):
            return None
        return {'v': 1, 'map_version_id': rec['map_version_id'], 'map_id': rec['central_map_id'],
                'map_version': rec['central_map_version'], 'identity_sha256': identity_digest(rec['expected'])}

    def gate_map_permit_problem(self, robot_id):
        """[D12] 저장 지도 arm·주행의 게이트 조건(None=통과). 게이트가 허가 검사를 지원한다고 보고해야 하고, arm돼 있으면(또는 모르면)
        게이트가 보고한 현재 arm의 허가가 지금 선택한 지도와 같아야 한다. 설정값·환경변수·API로 끄는 길은 두지 않는다."""
        r = self.robots.get(robot_id)
        if not r or runtime_view(r).get('central') != 'ONLINE':
            return 'GATE_PERMIT_UNAVAILABLE'
        central = ((r.get('state') or {}).get('distributed') or {}).get('central') or {}
        gate = central.get('goal_gate') if isinstance(central.get('goal_gate'), dict) else {}
        permit = self.map_permit_for(robot_id)
        if type(gate.get('map_permit_api')) is not int or gate['map_permit_api'] != 1 or permit is None:
            return 'GATE_PERMIT_UNAVAILABLE'
        if gate.get('armed') is not False and gate.get('map_permit') != permit:
            return 'GATE_PERMIT_MISMATCH'
        return None

    def saved_map_block(self, robot_id):
        """이동 임무(웹·RMF·guide)의 지도 조건. motion_map_block에 더해, 선택이 없으면 실시간 지도 임무인지 저장소와 대조한다."""
        block = self.motion_map_block(robot_id)
        if block or self.central_map_selection(robot_id):
            return block
        return self.live_map_navigation_block(robot_id)

    def live_map_navigation_block(self, robot_id):
        """등록 지도를 실시간 지도라고 보고한 것이면 거부. 연결됐던 저장소가 사라지거나 조회가 실패해도 이동 임무는 거부한다."""
        if self.map_registry_lost():
            return 'SAVED_MAP_REGISTRY_UNAVAILABLE'
        if self.map_registry is None:
            return None
        try:
            registered = self._map_row(runtime_view(self.robots[robot_id]).get('map_id')) is not None
        except Exception:                                  # noqa: BLE001
            return 'SAVED_MAP_REGISTRY_UNAVAILABLE'
        return 'SAVED_MAP_LIVE_MAP_UNCONFIRMED' if registered else None

    def _central_map_instructions(self, rec):
        bdir = self.map_registry.one('SELECT storage_key FROM map_versions WHERE map_version_id=?', (rec['map_version_id'],))
        return {'mode': 'saved', 'map_yaml': f"{self.map_registry.bundles_dir}/{bdir['storage_key']}/map.yaml",
                'map_id': rec['central_map_id'], 'map_version': rec['central_map_version']}

    def request_central_map(self, robot_id, principal, body):
        """관리자 전용. action='select'(map_version_id) 또는 'clear'. 본인의 현재 Lease가 필요하고 미완료 이동·맵핑이 없어야 한다."""
        from .service import ApiError
        if not self.gate_enabled():
            raise ApiError(409, 'central_goal_gate_unavailable', 'Central 목표 게이트 연결이 꺼져 있습니다')
        if principal.role != 'admin':
            raise ApiError(403, 'forbidden', 'admin only')
        action = body.get('action') if isinstance(body, dict) else None
        if action not in ('select', 'clear'):
            raise ApiError(400, 'bad_action', "action must be 'select' or 'clear'")
        with self.lock, self.db.transaction():
            if robot_id not in self.robots:
                raise ApiError(404, 'unknown_robot', 'unknown robot')
            lease = self.lease_view(robot_id)
            if not lease or lease['owner'] != principal.name or body.get('lease_epoch') != lease['epoch']:
                raise ApiError(409, 'lease_required', '관리자 본인의 현재 Lease가 필요합니다')
            if self.db.one("SELECT 1 AS x FROM missions WHERE robot_id=? AND status NOT IN ('SUCCEEDED','FAILED','CANCELED','REJECTED','EXPIRED')", (robot_id,)):
                raise ApiError(409, 'mission_active', '끝나지 않은 이동 임무가 있어 지도를 바꿀 수 없습니다')
            mapping = self.mapping_block(robot_id)
            if mapping:
                raise ApiError(409, 'mapping_active', mapping)
            if action == 'clear':
                self.db.x('DELETE FROM meta WHERE k=?', (self._central_map_key(robot_id),))
                self.db.event('central_map', f'{principal.name}: saved map selection cleared', robot_id)
                return self.central_map_view(robot_id)
            mvid = body.get('map_version_id')
            if self.map_registry is None:
                raise ApiError(409, 'map_registry_unavailable', 'Map Registry가 연결돼 있지 않습니다')
            if not isinstance(mvid, str) or self._map_row(mvid) is None:
                raise ApiError(404, 'unknown_map_version', 'no such map version')
            if self._map_quarantined(mvid) is not False:
                raise ApiError(409, 'map_quarantined', '격리됐거나 격리 여부를 확인할 수 없는 지도입니다')
            if not self._map_integrity_ok(mvid):
                raise ApiError(409, 'map_integrity_failed', '지도 파일이 등록 해시와 다릅니다')
            try:
                meta = parse_ros_map_yaml(self.map_registry.read_bundle_file(mvid, 'map.yaml'))
                pgm = parse_pgm_p5(self.map_registry.read_bundle_file(mvid, 'map.pgm'))
                if not meta.get('negate', 0) and float(meta.get('free_thresh', 0.25)) > FREE_THRESH_MAX:
                    raise ApiError(409, 'map_unknown_as_free', 'free_thresh가 0.196보다 커서 미탐색 영역이 자유 공간이 됩니다')
                if pgm['width'] * pgm['height'] > MAX_CELLS:
                    raise ApiError(409, 'map_too_large', f'cells > {MAX_CELLS}')
                expected = from_pgm(pgm['pixel_bytes'], pgm['width'], pgm['height'],
                                    float(meta['resolution']), [float(v) for v in meta['origin']], 'map')
            except ApiError:
                raise
            except Exception as e:
                raise ApiError(409, 'map_unreadable', type(e).__name__)
            # [D12] 분산 선택은 게이트 허가가 있는 경로다: 상태가 VERIFIED이고 이 로봇 환경의 승인 근거(실차는 현장 승인·같은 로봇)가 있어야 한다.
            # 단일 구성(safety.saved_map_driving_problem)은 게이트 허가가 없으므로 실차를 계속 거부한다.
            row = self._map_row(mvid)
            problem = ('MAP_NOT_VERIFIED' if row['verification_status'] != 'VERIFIED' else self.map_scope_problem(robot_id, mvid))
            if problem:      # [D8] UNVERIFIED는 등록·조회·표시만. 위치추정 시험용 선택도 열지 않는다
                code = 'map_verification_not_real_site' if problem == 'MAP_VERIFICATION_NOT_REAL_SITE' else 'map_not_verified'
                raise ApiError(409, code, f'저장 지도 선택 거부({problem})')
            row = self._map_row(mvid)
            rec = {'map_version_id': mvid, 'central_map_id': mvid, 'central_map_version': row['pgm_sha256'][:16], 'expected': expected,
                   'selected_by': principal.name, 'selected_at': time.time(), 'verification_status': row['verification_status']}
            self.db.x('INSERT OR REPLACE INTO meta(k,v) VALUES(?,?)', (self._central_map_key(robot_id), json.dumps(rec)))
            self.db.event('central_map', f'{principal.name}: selected saved map {mvid} (not applied yet)', robot_id)
            out = self.central_map_view(robot_id)
            out['apply_instructions'] = self._central_map_instructions(rec)
            return out
