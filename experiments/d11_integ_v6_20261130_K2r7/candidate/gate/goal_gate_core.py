"""D5 Central 목표 게이트의 판단 로직(ROS 없음) — 목표 검증, 단일 활성 목표 소유, 무효화·취소, 주행 authorization 발급.

무엇을 막나: Nav2는 점유·미지·지도 밖 목표도 접수한다(D3 시험 r02d). "접수"는 안전 판정이 아니므로 이 게이트가 Nav2 앞에서
      지도·costmap·위치·센서·세션·경로를 확인하고, 통과한 목표 하나만 Nav2에 보낸다. D3 GOAL_VALIDATION_CONTRACT의 검사 순서를 따른다.
권한 구조(합치지 않는다)
  * 목표 수락 = 이 게이트의 판정. * 주행 arm = 운영자의 명시 행위(현재 central 세션·Edge boot/session/epoch·fault_epoch에 결속).
  * 주행 authorization = 활성 목표 + 유효한 arm일 때만 발급(20 Hz). CommandBinder는 이것이 있어야 Edge ApproveDrive를 요청한다.
  * Edge 승인·정지 = LIMO Edge Gate의 최종 권위. 이 게이트는 대신하지 않는다.
무효화: central 세션·Edge boot/session/epoch·fault_epoch 변화, Central 차단(D3 Fence), 센서 오래됨, 위치 상실, 저장 지도 버전 변경,
      목표가 새 지도에서 점유됨, 링크 상실, Fleet keepalive(Lease) 상실, 외부(게이트를 거치지 않은) Nav2 목표 → 목표 취소 + arm 해제.
      센서가 돌아와도 자동으로 다시 arm하거나 이전 목표를 보내지 않는다.
취소: 취소 요청과 실제 Action 종료를 구분한다. 제한 시간 안에 종료 결과가 없으면 CANCEL_UNCONFIRMED로 남고 새 목표를 거부한다.
단위: 위치 [m] (map 좌표계, x 동·y 북 방향의 평면 지도), yaw [rad], 시간 [s] (단조 시계), 격자값 -1 미지 / 0..100 점유 확률 또는 costmap 비용.
"""
from __future__ import annotations

import hashlib
import math
import uuid
from collections import OrderedDict
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

import safety_profile as sp

SOURCES = ('operator', 'patrol', 'guidance', 'frontier')
# Central(D3 ingress)이 항상 붙이는 "이 프로파일은 스스로 주행하지 않는다"는 표시. D5의 주행 권한은 이 게이트와 Edge 승인이 따로 판단한다.
D3_STANDING_BLOCK = 'OFFLINE_PROFILE_NO_MOTION'
BINDER_READY = ('STANDBY', 'APPROVING', 'ACTIVE')
# 안전 증거(Safety Gate·Watchdog·Edge Gate 감시 설정·시계·Edge 선언)의 필수 목록과 판정은 safety_profile이 가진다(SP1).

IDLE, PLANNING, ACTIVE, CANCELING, CANCEL_UNCONFIRMED = 'IDLE', 'PLANNING', 'ACTIVE', 'CANCELING', 'CANCEL_UNCONFIRMED'


@dataclass
class Grid:
    resolution: float
    origin_x: float
    origin_y: float
    data: np.ndarray            # int8, shape (height, width), 행 = y 증가 방향

    def cell(self, x: float, y: float) -> Optional[Tuple[int, int]]:
        col = int(math.floor((x - self.origin_x) / self.resolution))
        row = int(math.floor((y - self.origin_y) / self.resolution))
        h, w = self.data.shape
        return (row, col) if 0 <= row < h and 0 <= col < w else None

    def center(self, row: int, col: int) -> Tuple[float, float]:
        return (self.origin_x + (col + 0.5) * self.resolution, self.origin_y + (row + 0.5) * self.resolution)

    def disk(self, x: float, y: float, radius: float) -> Tuple[np.ndarray, bool]:
        """반경 안에 중심이 들어오는 셀들의 값과, 원이 지도 밖으로 나갔는지 여부."""
        n = int(math.ceil(radius / self.resolution)) + 1
        c0 = int(math.floor((x - self.origin_x) / self.resolution))
        r0 = int(math.floor((y - self.origin_y) / self.resolution))
        h, w = self.data.shape
        outside = not (c0 - n >= 0 and r0 - n >= 0 and c0 + n < w and r0 + n < h)
        r_lo, r_hi, c_lo, c_hi = max(r0 - n, 0), min(r0 + n + 1, h), max(c0 - n, 0), min(c0 + n + 1, w)
        if r_lo >= r_hi or c_lo >= c_hi:
            return np.empty(0, dtype=np.int8), True
        cols = self.origin_x + (np.arange(c_lo, c_hi) + 0.5) * self.resolution
        rows = self.origin_y + (np.arange(r_lo, r_hi) + 0.5) * self.resolution
        mask = (cols[None, :] - x) ** 2 + (rows[:, None] - y) ** 2 <= radius ** 2
        return self.data[r_lo:r_hi, c_lo:c_hi][mask], outside


def grid_version(g: Grid) -> str:
    """지도 내용 지문: 해상도·원점·크기·셀 값이 같으면 같은 값."""
    h = hashlib.sha256()
    h.update(('%.6f %.6f %.6f %d %d' % (g.resolution, g.origin_x, g.origin_y, *g.data.shape)).encode())
    h.update(np.ascontiguousarray(g.data).tobytes())
    return h.hexdigest()


def map_identity_digest(g: Grid) -> str:
    """저장 지도 허가 대조용 지문. 서버 `map_identity.identity_digest(from_grid(...))`와 같은 값을 낸다.

    학습 메모: 게이트가 받는 /map은 칸 값이 -1/0..100이고 첫 행이 지도 아래쪽이다. 서버의 기준 표현은 free=255,
    occupied=0, unknown=128이고 첫 행이 지도 위쪽이므로, 같은 규칙(25 미만 자유, 65 이상 점유)으로 바꾼 뒤 해시한다.
    게이트는 회전된 원점의 지도를 받지 않으므로 yaw는 0, 좌표계는 'map'이다."""
    data = np.asarray(g.data, dtype=np.int16)
    canonical = np.full(data.shape, 128, dtype=np.uint8)
    canonical[(data >= 0) & (data < 25)] = 255
    canonical[data >= 65] = 0
    content = hashlib.sha256(canonical[::-1].tobytes()).hexdigest()
    height, width = data.shape
    text = '|'.join([str(width), str(height), '%.6f' % g.resolution,
                     ','.join('%.6f' % (v + 0.0) for v in (g.origin_x, g.origin_y, 0.0)), 'map', content])
    return hashlib.sha256(text.encode()).hexdigest()


PERMIT_KEYS = ('v', 'map_version_id', 'map_id', 'map_version', 'identity_sha256')


def map_permit_problem(permit: Any, m: Optional['MapInfo']) -> Optional[str]:
    """이 지도에서 이 허가로 승인해도 되는지. None이면 통과.

    * 실시간 SLAM 지도는 허가를 쓰지 않는다(허가가 오면 서버와 게이트의 지도 인식이 어긋난 것이므로 거부).
    * 저장 지도는 서버가 승인 근거를 확인하고 만든 허가가 있어야 하며, 지금 받은 격자의 지문과 같아야 한다.
    * 지도를 아직 못 받았으면 여기서는 판정하지 않는다. 지도가 들어오면 arm 지속 확인이 다시 본다.
    한계: 허가는 arm과 같은 운영 요청 경로로 온다. 암호학적 승인 증명이 아니라 'arm을 이 지도 내용에 묶는' 검사다."""
    if m is None:
        return None
    if m.live:
        return None if permit is None else 'MAP_PERMIT_ON_LIVE_MAP'
    if permit is None:
        return 'MAP_PERMIT_REQUIRED'
    if (not isinstance(permit, dict) or set(permit) != set(PERMIT_KEYS) or type(permit['v']) is not int or permit['v'] != 1
            or not all(isinstance(permit[k], str) and 0 < len(permit[k]) <= 128 for k in PERMIT_KEYS[1:])):
        return 'MAP_PERMIT_MALFORMED'
    if (permit['map_id'], permit['map_version']) != (m.map_id, m.version) or permit['identity_sha256'] != map_identity_digest(m.grid):
        return 'MAP_PERMIT_MISMATCH'
    return None


@dataclass
class MapInfo:
    map_id: str
    version: str                # 저장 지도: Registry 버전 문자열, 실시간 SLAM: 'live'
    grid: Grid
    live: bool                  # True면 SLAM이 계속 갱신 → 버전 대신 내용 재검사로 판단
    content_hash: str = ''


@dataclass
class Policy:
    robot_radius: float = 0.18          # Nav2 robot_radius와 같게(원형 footprint). 실차 사각 footprint의 외접 반경 ~0.19 m
    occupied_threshold: int = 50        # 지도 셀 ≥ 이 값이면 점유
    costmap_inscribed: int = 99         # costmap(OccupancyGrid 표현)에서 99=내접, 100=치명. 로봇 중심이 99 이상이면 충돌
    path_end_tolerance: float = 0.15    # 경로 끝과 목표의 허용 거리. NavFn tolerance가 다른 지점으로 바꾼 경로를 거부
    start_unknown_radius: float = 0.30  # 출발 지점 주변은 SLAM 초기에 미지일 수 있어 경로 검사에서 제외
    frontier_snap_radius: float = 0.60  # Frontier 목표 주변에서 안전한 접근 지점을 찾는 반경
    frontier_min_travel: float = 0.20   # 접근 지점이 로봇 위치와 거의 같으면 거부(같은 Frontier 반복 방지)
    goal_clearance_margin: float = 0.07  # 목표 지점은 점유 셀과 robot_radius+margin 이상 떨어질 것(g01: 벽 0.11 m 접근 뒤 ICP 래치)
    safety_age_max: float = 1.0
    central_age_max: float = 1.0
    edge_age_max: float = 0.6
    localization_age_max: float = 1.0
    plan_timeout: float = 5.0
    cancel_timeout: float = 5.0
    arm_timeout: float = 3.0
    profile: str = sp.DEFAULT_PROFILE   # SP1: 지정하지 않으면 real_drive(가장 엄격). 모르는 이름은 GoalGate 생성에서 실패
    keepalive_timeout: float = 3.0
    request_ttl_max: float = 30.0


@dataclass
class Request:
    request_id: str
    source: str
    x: float
    y: float
    yaw: float
    frame_id: str = 'map'
    map_id: Optional[str] = None
    map_version: Optional[str] = None
    central_session: Optional[str] = None
    edge: Optional[Dict[str, Any]] = None       # {boot_id, session_id, epoch}
    ttl_s: float = 10.0
    owner_id: Optional[str] = None              # keepalive를 보내야 하는 요청자(Fleet Agent). None이면 keepalive 불요
    lease_id: Optional[str] = None
    lease_epoch: Optional[int] = None

    @staticmethod
    def parse(d: Dict[str, Any]) -> 'Request':
        rid, source = d.get('request_id'), d.get('source')
        pose = d.get('pose') or {}
        if not isinstance(rid, str) or not 0 < len(rid) <= 80 or source not in SOURCES or source == 'frontier':
            raise ValueError('MALFORMED_REQUEST')
        vals = [pose.get('x'), pose.get('y'), pose.get('yaw', 0.0), d.get('ttl_s', 10.0)]
        if any(type(v) not in (int, float) for v in vals):
            raise ValueError('MALFORMED_REQUEST')
        edge = d.get('edge')
        if not isinstance(edge, dict) or not isinstance(d.get('central_session'), str):
            raise ValueError('MISSING_BINDING')   # 세션 결속이 없는 요청은 어느 세대를 겨냥했는지 알 수 없다
        owner = d.get('owner_id')
        return Request(rid, source, float(vals[0]), float(vals[1]), float(vals[2]), str(pose.get('frame_id', '')),
                       d.get('map_id'), d.get('map_version'), d.get('central_session'), edge, float(vals[3]),
                       owner if isinstance(owner, str) else None, d.get('lease_id'), d.get('lease_epoch'))


# ---------------------------------------------------------------- 상태 검사
def central_problem(s: Dict[str, Any], p: Policy) -> Optional[str]:
    c = s.get('central')
    if not c or c.get('age_s', 1e9) > p.central_age_max:
        return 'CENTRAL_STATE_STALE'
    blocks = [b for b in c.get('blocks', []) if b != D3_STANDING_BLOCK]
    if blocks:
        return 'CENTRAL_BLOCKED:' + str(blocks[0])
    if not c.get('sensor_fresh') or not c.get('edge_session'):
        return 'SENSOR_NOT_FRESH'
    return None


def edge_problem(s: Dict[str, Any], p: Policy, require_binder: bool = True, approval: bool = False) -> Optional[str]:
    """require_binder=False: 목표 검증용(링크·writer·boot 일치만). 명령 세션 준비(binder)는 주행 권한(arm)의 조건이다.
    approval=True: 새 arm·새 목표 판정(Safety Gate NORMAL 요구). False: 승인된 주행의 지속 확인.
    확인 순서: 링크 → writer → 부팅 일치 → 프로파일의 필수 안전 증거 → 명령 세션."""
    e = s.get('edge')
    if not e or not e.get('link') or e.get('age_s', 1e9) > p.edge_age_max:
        return 'EDGE_LINK_LOST'
    if e.get('writer_fault'):
        return 'FOREIGN_WRITER:' + ','.join(sorted(e['writer_fault']))
    c = s.get('central') or {}
    if str(c.get('edge_boot')) != str(e.get('boot_id')):
        return 'EDGE_BOOT_MISMATCH'               # D3가 받은 센서 세대와 명령 경로가 보는 Edge가 다른 부팅
    # 필수 증거는 프로파일이 정한다(SP1). 입력에 들어온 '필수 여부' 표시는 쓰지 않는다: 실행 옵션으로 뺄 수 없다.
    # 차단은 상태 이름까지 본다 — 래치 상태로 정지해 있으면 cmd_blocked가 False다(D5 g03·g04). 해제는 LIMO 쪽 절차뿐이다.
    profile = sp.get(p.profile)
    problem = sp.evidence_problem(profile, e, approval)
    if problem:
        return problem
    if require_binder and e.get('binder') not in BINDER_READY:
        return 'EDGE_NOT_READY:%s:%s' % (e.get('binder'), e.get('binder_reason'))
    return None


def profile_problem(p: Policy, s: Dict[str, Any]) -> Optional[str]:
    """프로파일 자체 때문에 승인할 수 없는 사유: 주행 없는 프로파일, 게이트 시계 설정(sim/벽)과 프로파일의 불일치."""
    profile = sp.get(p.profile)
    if not profile.drive:
        return 'PROFILE_NO_DRIVE:' + profile.name
    sim = s.get('sim_time')
    if profile.sim_time is not None and (type(sim) is not bool or sim is not profile.sim_time):
        return 'PROFILE_SIM_MISMATCH:%s:use_sim_time=%s' % (profile.name, sim)
    return None


def identity(s: Dict[str, Any]) -> Tuple:
    """현재 세대 식별자 묶음. 목표·arm은 이 값에 결속되고, 하나라도 바뀌면 무효다."""
    c, e = s.get('central') or {}, s.get('edge') or {}
    es = c.get('edge_session') or [None, None]
    # 앞 5개: Central·Edge 세대(기존). 뒤: 안전 계층 세대(SP1) — 어느 하나라도 바뀌면 옛 승인은 무효다.
    return (c.get('session'), str(c.get('edge_boot')), es[0], es[1], e.get('fault_epoch')) + sp.generation(e)


def mapping_readiness_problem(s: Dict[str, Any], p: Policy) -> Optional[str]:
    """맵핑 임무의 시작 조건: 실시간 SLAM 지도와 유효한 map TF. 목표 판정(validate)과 같은 위치추정 기준을 쓴다."""
    m: Optional[MapInfo] = s.get('map')
    if m is None:
        return 'MAP_UNAVAILABLE'
    if not m.live:
        return 'MAPPING_NEEDS_LIVE_MAP'
    loc = s.get('localization') or {}
    if not loc.get('ok') or loc.get('age_s', 1e9) > p.localization_age_max:
        return 'LOCALIZATION_INVALID:' + str(loc.get('reason', 'NONE'))
    return None


def validate(req: Request, s: Dict[str, Any], p: Policy) -> Tuple[Optional[str], Optional[Tuple[float, float]]]:
    """(거부 코드, 보낼 목표 좌표). 첫 실패에서 중단하고 사유 하나를 남긴다. Frontier는 안전한 접근 지점으로 좌표를 바꿀 수 있다."""
    c = s.get('central') or {}
    es = c.get('edge_session') or [None, None]
    if req.source != 'frontier':
        edge = req.edge or {}
        if (req.central_session != c.get('session') or str(edge.get('boot_id')) != str(c.get('edge_boot'))
                or edge.get('session_id') != es[0] or edge.get('epoch') != es[1]):
            return 'SESSION_MISMATCH', None
    problem = profile_problem(p, s) or central_problem(s, p) or edge_problem(s, p, require_binder=False, approval=True)
    if problem:
        return problem, None
    m: Optional[MapInfo] = s.get('map')
    if m is None:
        return 'MAP_UNAVAILABLE', None
    if req.source != 'frontier':
        if req.map_id != m.map_id or (not m.live and req.map_version != m.version) or (m.live and req.map_version not in ('live', None)):
            return 'MAP_VERSION_MISMATCH', None
    loc = s.get('localization') or {}
    if not loc.get('ok') or loc.get('age_s', 1e9) > p.localization_age_max:
        return 'LOCALIZATION_INVALID:' + str(loc.get('reason', 'NONE')), None
    if req.frame_id != 'map':
        return 'FRAME_NOT_MAP', None
    if not all(math.isfinite(v) for v in (req.x, req.y, req.yaw)) or max(abs(req.x), abs(req.y)) > 1000:
        return 'NON_FINITE', None
    cm: Optional[Grid] = s.get('costmap')
    if cm is None:
        return 'COSTMAP_UNAVAILABLE', None
    if req.source == 'frontier':
        if m.grid.cell(req.x, req.y) is None:
            return 'OUT_OF_MAP', None
        point = frontier_approach(req.x, req.y, m.grid, cm, loc.get('pose'), p)
        return (None, point) if point else ('FRONTIER_NO_SAFE_APPROACH', None)
    return check_point(req.x, req.y, m.grid, cm, p), (req.x, req.y)


def check_point(x: float, y: float, grid: Grid, costmap: Grid, p: Policy) -> Optional[str]:
    cell = grid.cell(x, y)
    if cell is None:
        return 'OUT_OF_MAP'
    value = int(grid.data[cell])
    if value >= p.occupied_threshold:
        return 'OCCUPIED_OR_LETHAL'
    if value < 0:
        return 'UNKNOWN_NOT_ALLOWED'
    cc = costmap.cell(x, y)
    if cc is None:
        return 'OUT_OF_COSTMAP'
    cost = int(costmap.data[cc])
    if cost >= p.costmap_inscribed:
        return 'OCCUPIED_OR_LETHAL'
    if cost < 0:
        return 'UNKNOWN_NOT_ALLOWED'
    values, outside = grid.disk(x, y, p.robot_radius)
    if outside:
        return 'OUT_OF_MAP'
    near, _ = grid.disk(x, y, p.robot_radius + p.goal_clearance_margin)
    if (near >= p.occupied_threshold).any():
        return 'FOOTPRINT_COLLISION'
    if (values < 0).any():
        return 'UNKNOWN_NOT_ALLOWED'
    return None


def frontier_approach(x: float, y: float, grid: Grid, costmap: Grid, robot: Optional[Tuple], p: Policy):
    """Frontier 중심은 대개 미지 셀이다. 미지로 들어가는 대신, 근처에서 footprint 전체가 확인된 자유 공간인 지점 중 가장 가까운 곳을 고른다."""
    n = int(math.ceil(p.frontier_snap_radius / grid.resolution))
    c0 = int(math.floor((x - grid.origin_x) / grid.resolution))
    r0 = int(math.floor((y - grid.origin_y) / grid.resolution))
    cands = []
    for dr in range(-n, n + 1):
        for dc in range(-n, n + 1):
            r, c = r0 + dr, c0 + dc
            if not (0 <= r < grid.data.shape[0] and 0 <= c < grid.data.shape[1]):
                continue
            if not 0 <= int(grid.data[r, c]) < p.occupied_threshold:
                continue
            px, py = grid.center(r, c)
            d = math.hypot(px - x, py - y)
            if d <= p.frontier_snap_radius:
                cands.append((d, px, py))
    for _, px, py in sorted(cands):
        if robot is not None and math.hypot(px - robot[0], py - robot[1]) < p.frontier_min_travel:
            continue
        if check_point(px, py, grid, costmap, p) is None:
            return (px, py)
    return None


def check_path(points: List[Tuple[float, float]], goal: Tuple[float, float], s: Dict[str, Any], p: Policy) -> Optional[str]:
    """ComputePathToPose 결과 검사. 경로 존재만으로는 부족하다: 끝점 일치, 미지·점유 통과 여부를 셀 단위로 본다."""
    if len(points) < 2 and (not points or math.hypot(points[0][0] - goal[0], points[0][1] - goal[1]) > p.path_end_tolerance):
        return 'UNREACHABLE'
    if math.hypot(points[-1][0] - goal[0], points[-1][1] - goal[1]) > p.path_end_tolerance:
        return 'PATH_ENDPOINT_MISMATCH'
    m, cm, loc = s.get('map'), s.get('costmap'), s.get('localization') or {}
    if m is None or cm is None:
        return 'MAP_UNAVAILABLE'
    start = loc.get('pose') or points[0]
    prev = points[0]
    for point in points:
        # 경로 점 간격이 격자보다 크면 사이 셀도 본다.
        steps = max(1, int(math.hypot(point[0] - prev[0], point[1] - prev[1]) / (m.grid.resolution * 0.5)))
        for k in range(1, steps + 1):
            x = prev[0] + (point[0] - prev[0]) * k / steps
            y = prev[1] + (point[1] - prev[1]) * k / steps
            near_start = math.hypot(x - start[0], y - start[1]) <= p.start_unknown_radius
            cell = m.grid.cell(x, y)
            if cell is None:
                return 'PATH_OUT_OF_MAP'
            v = int(m.grid.data[cell])
            if v >= p.occupied_threshold:
                return 'PATH_THROUGH_OCCUPIED'
            if v < 0 and not near_start:
                return 'PATH_THROUGH_UNKNOWN'
            cc = cm.cell(x, y)
            if cc is not None and int(cm.data[cc]) >= p.costmap_inscribed and not near_start:
                return 'PATH_THROUGH_LETHAL'
        prev = point
    return None


# ---------------------------------------------------------------- 상태기계
@dataclass
class Goal:
    req: Request
    token: str
    bound: Tuple
    map_key: Tuple
    target: Tuple[float, float]
    created: float
    authorization_id: str = ''
    nav_sent: bool = False


@dataclass
class Arm:
    arm_id: str
    bound: Tuple
    operator: str
    since: float
    map_permit: Optional[Dict[str, Any]] = None   # 저장 지도 허가(실시간 지도 arm은 None)


class GoalGate:
    """actions: ('plan', token, x, y, yaw) ('send_nav', token, x, y, yaw) ('cancel_nav', token) ('edge_open',)
    ('result', request_id, outcome, code) ('event', {...}). 호출자(노드)가 실행하고 결과를 on_* 로 돌려준다."""

    def __init__(self, policy: Optional[Policy] = None):
        self.p = policy or Policy()
        sp.get(self.p.profile)                 # 모르는 프로파일은 여기서 실패한다
        self.state = IDLE
        self.goal: Optional[Goal] = None
        self.pending_frontier: Optional[Request] = None
        self.arm: Optional[Arm] = None
        self.arm_pending: Optional[Tuple[str, float]] = None
        self.arm_ctx: Optional[Dict[str, Any]] = None   # 대기 요청의 ID·요청 시점 세대·Edge 세션을 열었는지(arm_pending과 함께 생기고 없어진다)
        self.s: Dict[str, Any] = {}
        self.requests: 'OrderedDict[str, Dict[str, Any]]' = OrderedDict()   # request_id → 최종/현재 상태(멱등)
        self.keepalive: Dict[str, Tuple[float, Any]] = {}
        self.foreign: List[str] = []
        self.last_reject: Optional[str] = None
        self.last_invalidation: Optional[str] = None
        self.cancel_started = 0.0
        self.cancel_reason = ''
        self.mapping = 'IDLE'              # IDLE / RUNNING / PAUSE_REQUESTED / PAUSED / STOP_REQUESTED / STOPPED
        self.mapping_requested_at = 0.0    # 지금의 정지 요청을 받은 시각

    # ---- 보조 ----
    def _record(self, rid: str, outcome: str, code: str = '') -> Tuple:
        self.requests[rid] = {'outcome': outcome, 'code': code}
        self.requests.move_to_end(rid)
        while len(self.requests) > 500:
            self.requests.popitem(last=False)
        return ('result', rid, outcome, code)

    def _reject(self, rid: str, code: str) -> List[Tuple]:
        self.last_reject = code
        return [self._record(rid, 'REJECTED', code)]

    def arm_problem(self, approval: bool = False) -> Optional[str]:
        if self.arm is None:
            return 'NOT_ARMED'
        now_id = identity(self.s)
        if now_id[:5] != self.arm.bound[:5]:
            return 'GENERATION_CHANGED'
        problem = profile_problem(self.p, self.s) or central_problem(self.s, self.p) or edge_problem(self.s, self.p, approval=approval)
        if problem:
            return problem
        # [지도 허가] 승인 뒤 지도가 바뀌었거나 허가 없이 저장 지도가 들어오면 주행 권한을 잃는다.
        problem = map_permit_problem(self.arm.map_permit, self.s.get('map'))
        if problem:
            return problem
        # 증거가 지금은 정상이어도 승인 뒤에 Watchdog·Safety Gate가 재시작·trip했다면 옛 승인으로 다시 움직이지 않는다.
        return None if now_id == self.arm.bound else 'SAFETY_GENERATION_CHANGED'

    # ---- 운영자 ----
    def arm_request(self, operator: str, central_session: str, now: float, map_permit: Any = None) -> List[Tuple]:
        if central_session != (self.s.get('central') or {}).get('session'):
            return [('event', {'type': 'arm_rejected', 'code': 'SESSION_MISMATCH'})]
        problem = profile_problem(self.p, self.s) or central_problem(self.s, self.p)
        if problem:
            self.last_reject = 'ARM_FAILED:' + problem
            return [('event', {'type': 'arm_rejected', 'code': problem})]
        e = self.s.get('edge') or {}
        if not e.get('link') or e.get('age_s', 1e9) > self.p.edge_age_max:
            return [('event', {'type': 'arm_rejected', 'code': 'EDGE_LINK_LOST'})]
        # 저장 지도는 허가가 맞아야 승인 절차를 시작한다. 거부는 이미 있는 arm을 건드리지 않는다.
        problem = map_permit_problem(map_permit, self.s.get('map'))
        if problem:
            self.last_reject = 'ARM_FAILED:' + problem
            return [('event', {'type': 'arm_rejected', 'code': problem})]
        # 이미 유효한 arm의 확인은 '지속' 기준이다. 승인 기준으로 보면 판정 중(STALL_PENDING)의 재요청이 유효한 arm을 버린다.
        if self.arm is not None and self.arm_problem() is None and self.arm.map_permit == map_permit:
            return [('event', {'type': 'armed', 'arm_id': self.arm.arm_id, 'code': 'ALREADY_ARMED'})]
        self.arm = None
        previous = self.arm_ctx if self.arm_pending is not None else None
        rid = uuid.uuid4().hex[:12]
        self.arm_pending = (operator, now)
        # [P1] 요청을 **이 시점의 Central·Edge·안전 계층 세대**에 묶는다. 하나라도 바뀌면 이 요청은 승인되지 않는다.
        self.arm_ctx = {'id': rid, 'bound': identity(self.s), 'opened': False,
                        'map_permit': dict(map_permit) if isinstance(map_permit, dict) else None}
        actions: List[Tuple] = []
        if previous is not None:                       # 연속 요청: 앞 요청은 버린다(그 요청으로는 더 승인하지 않는다)
            actions.append(('event', {'type': 'arm_superseded', 'request_id': previous['id'], 'by': rid}))
        if e.get('binder') == 'HOLD' or (previous is not None and previous['opened']):
            actions.append(('edge_open', rid))         # 앞 요청이 열던 세션은 새 요청이 넘겨받는다(회수 권한도 함께)
            self.arm_ctx['opened'] = True
        return actions + self._try_arm(now)

    def _try_arm(self, now: float) -> List[Tuple]:
        if self.arm_pending is None:
            return []
        operator, since = self.arm_pending
        ctx = self.arm_ctx or {}
        # [P1] 세대가 바뀌었으면 조건이 정상이어도 앞 세대의 승인 요청이다. 알 수 없게 된 값도 '바뀐 것'으로 본다(닫히는 방향).
        if identity(self.s) != ctx.get('bound'):
            return self._drop_pending('ARM_REQUEST_GENERATION_CHANGED')
        problem = profile_problem(self.p, self.s) or central_problem(self.s, self.p) or edge_problem(self.s, self.p, approval=True) \
            or map_permit_problem(ctx.get('map_permit'), self.s.get('map'))   # 대기 중에 지도가 바뀌어도 승인하지 않는다
        # [P0] 시한을 **성공보다 먼저** 본다. 상태 갱신이 끊겼다가 조건이 회복된 상태가 처음 들어와도, 시한이 지난 요청은 승인하지
        # 않는다(오래된 승인 요청이 지금의 주행 권한이 되지 않게). 경계는 그대로 '초과'에서 만료한다.
        if now - since > self.p.arm_timeout:
            # 문제가 남아 있으면 이전처럼 그 사유, 회복됐으면 만료 자체가 사유
            return self._drop_pending(problem or 'ARM_REQUEST_EXPIRED')
        if problem is None:
            self.arm_pending, self.arm_ctx = None, None   # 세션은 이제 승인이 쓴다: 이 요청 ID로는 회수하지 않는다
            self.arm = Arm(uuid.uuid4().hex[:12], identity(self.s), operator, now, ctx.get('map_permit'))
            return [('event', {'type': 'armed', 'arm_id': self.arm.arm_id, 'code': 'OK', 'request_id': ctx.get('id')})]
        return []

    def _withdraw_actions(self) -> List[Tuple]:
        """대기 요청이 Edge 세션을 열었다면 그 요청 ID로 회수를 요청한다(결속기가 안전한 경우에만 닫는다)."""
        ctx = self.arm_ctx
        return [('edge_withdraw', ctx['id'])] if self.arm_pending is not None and ctx and ctx['opened'] else []

    def _drop_pending(self, code: str) -> List[Tuple]:
        actions = self._withdraw_actions()
        rid = (self.arm_ctx or {}).get('id')
        self.arm_pending, self.arm_ctx = None, None
        self.last_reject = 'ARM_FAILED:' + code
        return actions + [('event', {'type': 'arm_rejected', 'code': code, 'request_id': rid})]

    def disarm(self, why: str, now: float) -> List[Tuple]:
        self.arm = None
        actions: List[Tuple] = self._withdraw_actions()   # 대기 요청만 회수한다. 승인된 arm의 세션은 권한 철회로 0 속도가 된다
        self.arm_pending, self.arm_ctx = None, None
        if self.pending_frontier is not None:
            actions.append(self._record(self.pending_frontier.request_id, 'INVALIDATED', why))
            self.pending_frontier = None
        if self.mapping == 'RUNNING':
            self.mapping = 'PAUSE_REQUESTED'
            self.mapping_requested_at = now
            actions.append(('explore', False))
        self.last_invalidation = why
        return actions + self._cancel_active(why, now) + [('event', {'type': 'disarmed', 'code': why})]

    def mapping_op(self, op: str, now: float) -> List[Tuple]:
        """START/RESUME은 arm이 유효해야 한다. PAUSE/STOP은 '요청' 상태가 되고, 실제 정지 증거가 있어야 PAUSED/STOPPED."""
        if op in ('start', 'resume'):
            problem = self.arm_problem(approval=True)
            if problem:
                return [('event', {'type': 'mapping_rejected', 'op': op, 'code': 'DRIVE_NOT_AUTHORIZED:' + problem})]
            problem = mapping_readiness_problem(self.s, self.p)
            if problem:
                return [('event', {'type': 'mapping_rejected', 'op': op, 'code': 'MAPPING_NOT_READY:' + problem})]
            # RESUME은 정지가 **확인된** PAUSED에서만. PAUSE_REQUESTED는 아직 정지 증거가 없으므로 재개하지 않는다.
            if op == 'resume' and self.mapping != 'PAUSED':
                return [('event', {'type': 'mapping_rejected', 'op': op, 'code': 'NOT_PAUSED'})]
            # 같은 이유로 START도 정지 요청이 확인되기 전에는 받지 않는다(RESUME 금지를 START로 우회하지 못하게).
            if op == 'start' and self.mapping in ('PAUSE_REQUESTED', 'STOP_REQUESTED'):
                return [('event', {'type': 'mapping_rejected', 'op': op, 'code': 'STOP_NOT_CONFIRMED'})]
            if self.state == CANCEL_UNCONFIRMED:
                return [('event', {'type': 'mapping_rejected', 'op': op, 'code': 'CANCEL_UNCONFIRMED'})]
            if self.goal is not None and self.goal.req.source != 'frontier':
                return [('event', {'type': 'mapping_rejected', 'op': op, 'code': 'NAVIGATION_GOAL_ACTIVE'})]
            self.mapping = 'RUNNING'
            return [('explore', True), ('event', {'type': 'mapping', 'state': self.mapping})]
        if op in ('pause', 'stop'):
            if self.mapping in ('IDLE', 'STOPPED') and op == 'pause':
                return [('event', {'type': 'mapping_rejected', 'op': op, 'code': 'NOT_RUNNING'})]
            # 종료 요청이 확인되기 전의 PAUSE는 받되(끄는 방향) 일시 정지로 낮추지 않는다. 낮추면 확인 뒤 RESUME이 열려 종료한 맵핑이 재개된다.
            if not (op == 'pause' and self.mapping == 'STOP_REQUESTED'):
                self.mapping_requested_at = now      # 새 요청마다 확인 시간을 다시 센다(확인이 늦어지는 쪽)
                self.mapping = 'PAUSE_REQUESTED' if op == 'pause' else 'STOP_REQUESTED'
            actions = [('explore', False), ('event', {'type': 'mapping', 'state': self.mapping})]
            if self.pending_frontier is not None:
                actions.append(self._record(self.pending_frontier.request_id, 'INVALIDATED', 'MAPPING_' + op.upper()))
                self.pending_frontier = None
            if self.goal is not None and self.goal.req.source == 'frontier':
                actions += self._cancel_active('MAPPING_' + op.upper(), now)
            return actions
        return [('event', {'type': 'mapping_rejected', 'op': op, 'code': 'UNKNOWN_OP'})]

    def _observed_stop_since_request(self, motion: Dict[str, Any], now: float) -> bool:
        """요청 뒤에 **관측한** 정지가 1.0 s 이상인가. 마지막 odometry를 받은 시각까지만 센다(시계만 흘러서는 확인되지 않는다).

        한계: 노드는 측정 시각이 아니라 받은 시각을 쓰므로, 요청 전에 측정되고 늦게 받은 값은 구분하지 못한다."""
        age, stationary = motion.get('odom_age_s'), motion.get('stationary_s')
        if not all(type(v) in (int, float) and math.isfinite(v) and v >= 0 for v in (age, stationary)):
            return False
        last = now - age
        start = max(now - stationary, self.mapping_requested_at)
        return last - start >= 1.0

    def save_allowed(self) -> Optional[str]:
        """지도 저장은 실제 정지가 확인된 상태에서만. None이면 허용."""
        if self.mapping not in ('PAUSED', 'STOPPED', 'IDLE'):
            return 'MAPPING_NOT_PAUSED:' + self.mapping
        if self.state != IDLE:
            return 'GOAL_STILL_' + self.state
        motion = self.s.get('motion') or {}
        if motion.get('odom_age_s', 1e9) > 1.0 or motion.get('stationary_s', 0.0) < 1.0:
            return 'STATIONARY_NOT_CONFIRMED'
        if self.s.get('map') is None:
            return 'MAP_UNAVAILABLE'
        return None

    def keep_alive(self, owner_id: str, lease_epoch: Any, now: float) -> None:
        self.keepalive[owner_id] = (now, lease_epoch)

    # ---- 목표 ----
    def request(self, req: Request, now: float) -> List[Tuple]:
        if req.request_id in self.requests:
            prev = self.requests[req.request_id]              # 같은 요청 ID는 다시 실행하지 않고 이전 판정을 돌려준다
            return [('result', req.request_id, prev['outcome'], prev['code'])]
        if self.state == CANCEL_UNCONFIRMED:
            return self._reject(req.request_id, 'CANCEL_UNCONFIRMED')
        if self.foreign:
            return self._reject(req.request_id, 'FOREIGN_NAV_GOAL_ACTIVE')
        # 맵핑과 항법은 동시에 켜지지 않는다: 운영자·안내 목표는 맵핑이 IDLE/STOPPED일 때만 받는다(PAUSED도 세션이 열려 있다).
        if req.source != 'frontier' and self.mapping not in ('IDLE', 'STOPPED'):
            return self._reject(req.request_id, 'MAPPING_ACTIVE:' + self.mapping)
        if req.source == 'frontier':
            if self.mapping != 'RUNNING':
                return self._reject(req.request_id, 'MAPPING_NOT_RUNNING')
            if self.goal is not None and self.goal.req.source == 'frontier':
                # explore_lite의 목표 교체(선점). 범용 큐가 아니라 한 칸이며, 이전 목표의 종료 확인 뒤에만 보낸다.
                actions = []
                if self.pending_frontier is not None:
                    actions.append(self._record(self.pending_frontier.request_id, 'INVALIDATED', 'PREEMPTED'))
                self.pending_frontier = req
                actions.append(self._record(req.request_id, 'PENDING', 'WAIT_PREVIOUS_TERMINAL'))
                if self.state != CANCELING:
                    actions += self._cancel_active('FRONTIER_PREEMPTED', now)
                return actions
        if self.state != IDLE:
            return self._reject(req.request_id, 'BUSY')
        if not 0 < req.ttl_s <= self.p.request_ttl_max:
            return self._reject(req.request_id, 'BAD_TTL')
        code, target = validate(req, self.s, self.p)
        if code:
            return self._reject(req.request_id, code)
        problem = self.arm_problem(approval=True)
        if problem:
            return self._reject(req.request_id, 'DRIVE_NOT_AUTHORIZED:' + problem)
        if req.owner_id is not None:
            ka = self.keepalive.get(req.owner_id)
            if ka is None or now - ka[0] > self.p.keepalive_timeout or ka[1] != req.lease_epoch:
                return self._reject(req.request_id, 'OWNER_KEEPALIVE_MISSING')
        m = self.s['map']
        self.goal = Goal(req, uuid.uuid4().hex, identity(self.s), (m.map_id, m.version), target, now)
        self.state = PLANNING
        return [self._record(req.request_id, 'VALIDATING', ''), ('plan', self.goal.token, target[0], target[1], req.yaw)]

    def on_path(self, token: str, ok: bool, points: List[Tuple[float, float]], now: float) -> List[Tuple]:
        g = self.goal
        if g is None or g.token != token or self.state != PLANNING:
            return []
        if now - g.created > g.req.ttl_s:
            return self._finish('REJECTED', 'EXPIRED')
        code = 'UNREACHABLE' if not ok else check_path(points, g.target, self.s, self.p)
        if not code:
            code = self._invalid_now(g, now)                  # 계획하는 동안 세대·지도·위치가 바뀌었는지 다시 확인
        if code:
            return self._finish('REJECTED', code)
        g.authorization_id = '%s:%s' % (self.arm.arm_id, g.token[:12])
        g.nav_sent = True
        self.state = ACTIVE
        return [self._record(g.req.request_id, 'ACTIVE', ''), ('send_nav', g.token, g.target[0], g.target[1], g.req.yaw)]

    def on_nav_response(self, token: str, accepted: bool, now: float) -> List[Tuple]:
        if self.goal is None or self.goal.token != token:
            return []
        if not accepted:
            return self._finish('ABORTED', 'NAV2_REJECTED')
        return []

    def on_nav_result(self, token: str, status: str, now: float) -> List[Tuple]:
        """status: SUCCEEDED / ABORTED / CANCELED — Nav2 Action의 실제 종료."""
        if self.goal is None or self.goal.token != token:
            return []
        if self.state in (CANCELING, CANCEL_UNCONFIRMED):
            outcome = 'CANCELED' if status == 'CANCELED' else status
            return self._finish(outcome, self.cancel_reason)
        return self._finish(status, '')

    def cancel(self, request_id: str, why: str, now: float) -> List[Tuple]:
        if self.pending_frontier is not None and self.pending_frontier.request_id == request_id:
            self.pending_frontier = None
            return [self._record(request_id, 'CANCELED', why)]
        if self.goal is None or self.goal.req.request_id != request_id:
            prev = self.requests.get(request_id)
            return [('event', {'type': 'cancel_ignored', 'request_id': request_id,
                               'code': prev['outcome'] if prev else 'UNKNOWN_REQUEST'})]
        return self._cancel_active(why, now)

    def on_foreign(self, ids: List[str], now: float) -> List[Tuple]:
        """게이트가 보내지 않은 Nav2 목표가 활성: 속도 출처를 알 수 없으므로 권한을 거두고 게이트 목표도 취소한다."""
        had = bool(self.foreign)
        self.foreign = list(ids)
        if ids and not had:
            return [('cancel_foreign',)] + self.disarm('FOREIGN_NAV_GOAL', now)
        return []

    def _cancel_active(self, why: str, now: float) -> List[Tuple]:
        g = self.goal
        if g is None or self.state in (CANCELING, CANCEL_UNCONFIRMED):
            return []
        if not g.nav_sent:
            return self._finish('CANCELED' if why.startswith(('USER', 'MAPPING', 'FRONTIER')) else 'INVALIDATED', why)
        self.state = CANCELING
        self.cancel_started, self.cancel_reason = now, why
        return [self._record(g.req.request_id, 'CANCELING', why), ('cancel_nav', g.token)]

    def _finish(self, outcome: str, code: str) -> List[Tuple]:
        g, self.goal = self.goal, None
        self.state = IDLE
        if outcome == 'REJECTED':
            self.last_reject = code
        actions: List[Tuple] = [self._record(g.req.request_id, outcome, code)]
        if self.pending_frontier is not None:
            req, self.pending_frontier = self.pending_frontier, None
            self.requests.pop(req.request_id, None)
            actions.append(('replay_frontier', req))          # 호출자가 다음 주기에 request()를 다시 부른다(재검증)
        return actions

    def _invalid_now(self, g: Goal, now: float) -> Optional[str]:
        now_id = identity(self.s)
        if now_id[:5] != g.bound[:5]:
            return 'GENERATION_CHANGED'
        problem = profile_problem(self.p, self.s) or central_problem(self.s, self.p) or edge_problem(self.s, self.p)
        if problem:
            return problem
        if now_id != g.bound:
            return 'SAFETY_GENERATION_CHANGED'
        if self.arm is None:
            return 'NOT_ARMED'
        m = self.s.get('map')
        if m is None:
            return 'MAP_UNAVAILABLE'
        if (m.map_id, m.version) != g.map_key:
            return 'MAP_VERSION_CHANGED'
        loc = self.s.get('localization') or {}
        if not loc.get('ok') or loc.get('age_s', 1e9) > self.p.localization_age_max:
            return 'LOCALIZATION_INVALID:' + str(loc.get('reason'))
        cell = m.grid.cell(*g.target)
        if cell is None or int(m.grid.data[cell]) >= self.p.occupied_threshold:
            return 'GOAL_BECAME_OCCUPIED'
        values, _ = m.grid.disk(*g.target, self.p.robot_radius)
        if (values >= self.p.occupied_threshold).any():
            return 'GOAL_FOOTPRINT_BECAME_OCCUPIED'
        if g.req.owner_id is not None:
            ka = self.keepalive.get(g.req.owner_id)
            if ka is None or now - ka[0] > self.p.keepalive_timeout:
                return 'OWNER_KEEPALIVE_LOST'
            if ka[1] != g.req.lease_epoch:
                return 'LEASE_EPOCH_CHANGED'
        return None

    # ---- 주기 ----
    def update(self, state: Dict[str, Any], now: float) -> List[Tuple]:
        self.s = state
        actions = self._try_arm(now)
        if self.arm is not None:
            problem = self.arm_problem()
            if problem:
                actions += self.disarm(problem, now)
        g = self.goal
        if g is not None:
            if self.state in (PLANNING, ACTIVE):
                code = self._invalid_now(g, now)
                if code == 'NOT_ARMED':
                    actions += self._cancel_active(self.last_invalidation or code, now)
                elif code:
                    # 목표 하나의 문제(지도 점유 등)는 목표만 취소, 세대·상태 문제는 arm까지 해제
                    if code.startswith(('GOAL_',)):
                        actions += self._cancel_active(code, now)
                    else:
                        actions += self.disarm(code, now)
            if self.state == PLANNING and self.goal is g and now - g.created > self.p.plan_timeout:
                actions += self._finish('REJECTED', 'PLAN_TIMEOUT')
            if self.state == CANCELING and now - self.cancel_started > self.p.cancel_timeout:
                self.state = CANCEL_UNCONFIRMED
                actions.append(self._record(g.req.request_id, 'CANCEL_UNCONFIRMED', self.cancel_reason))
                actions.append(('event', {'type': 'cancel_unconfirmed', 'request_id': g.req.request_id}))
        motion = state.get('motion') or {}
        still = motion.get('odom_age_s', 1e9) <= 1.0 and motion.get('stationary_s', 0.0) >= 1.0
        if (still and self.goal is None and self.mapping in ('PAUSE_REQUESTED', 'STOP_REQUESTED')
                and self._observed_stop_since_request(motion, now)):
            self.mapping = 'PAUSED' if self.mapping == 'PAUSE_REQUESTED' else 'STOPPED'
            actions.append(('event', {'type': 'mapping', 'state': self.mapping, 'evidence': 'stationary_odom'}))
        return actions

    def authority(self) -> Dict[str, Any]:
        g = self.goal
        ok = (g is not None and self.state == ACTIVE and not self.foreign and self.arm_problem() is None
              and identity(self.s) == g.bound)
        if not ok:
            return {'authorize': False}
        return {'authorize': True, 'authorization_id': g.authorization_id, 'boot_id': int(g.bound[1]),
                'fault_epoch': g.bound[4], 'request_id': g.req.request_id}

    def snapshot(self) -> Dict[str, Any]:
        c, e, m, g = self.s.get('central') or {}, self.s.get('edge') or {}, self.s.get('map'), self.goal
        problem = profile_problem(self.p, self.s) or central_problem(self.s, self.p) \
            or edge_problem(self.s, self.p, approval=self.arm is None)
        if problem in ('EDGE_NOT_READY:HOLD:NOT_OPENED', 'EDGE_NOT_READY:HOLD:OPEN_WITHDRAWN',
                       'EDGE_NOT_READY:HOLD:SESSION_CLOSED') and self.arm is None:   # [V3] 정상 종료 뒤의 대기도 정상
            problem = None          # arm 전의 정상 대기 상태(arm 요청이 세션을 연다). 고장으로 인한 HOLD는 그대로 표시한다
        loc = self.s.get('localization') or {}
        blocks = []
        if problem:
            blocks.append(problem)
        if not loc.get('ok'):
            blocks.append('LOCALIZATION_INVALID:' + str(loc.get('reason', 'NONE')))
        if m is None:
            blocks.append('MAP_UNAVAILABLE')
        if self.s.get('costmap') is None:
            blocks.append('COSTMAP_UNAVAILABLE')
        if self.arm is None:
            blocks.append('NOT_ARMED' + (':' + self.last_invalidation if self.last_invalidation else ''))
        if self.state == CANCEL_UNCONFIRMED:
            blocks.append('CANCEL_UNCONFIRMED')
        if self.foreign:
            blocks.append('FOREIGN_NAV_GOAL_ACTIVE')
        es = c.get('edge_session') or [None, None]
        profile = sp.get(self.p.profile)
        safety_view = {'profile': profile.name, 'drive_allowed_by_profile': profile.drive, 'required': list(profile.required),
                       'evidence': sp.evidence_report(profile, self.s.get('edge'))}
        # 최근 요청의 판정. Agent가 결과 토픽을 놓친 경우(재시작 등)에도 요청 ID로 종료 증거를 확인할 수 있게 한다.
        recent = [{'request_id': rid, 'outcome': v['outcome'], 'code': v['code']} for rid, v in list(self.requests.items())[-20:]]
        return {'safety_profile': safety_view, 'recent_results': recent, 'state': self.state, 'mapping': self.mapping,
                'armed': self.arm is not None,
                'arm_id': self.arm.arm_id if self.arm else None, 'arm_pending': self.arm_pending is not None,
                # 서버가 이 게이트의 지도 허가 지원 여부와 지금 arm에 묶인 허가를 확인한다.
                'map_permit_api': 1, 'map_permit': self.arm.map_permit if self.arm else None,
                'block_reasons': blocks, 'drive_authority': self.authority()['authorize'],
                'central_session': c.get('session'),
                'edge': {'boot_id': c.get('edge_boot'), 'session_id': es[0], 'epoch': es[1],
                         'fault_epoch': e.get('fault_epoch'), 'binder': e.get('binder'),
                         'binder_reason': e.get('binder_reason'), 'state': e.get('edge_state')},
                'map': None if m is None else {'map_id': m.map_id, 'map_version': m.version, 'live': m.live,
                                               'content_hash': m.content_hash[:16]},
                'localization': {k: loc.get(k) for k in ('ok', 'reason', 'age_s', 'pose')},
                'active': None if g is None else {'request_id': g.req.request_id, 'source': g.req.source,
                                                  'target': list(g.target), 'authorization_id': g.authorization_id},
                'last_reject': self.last_reject, 'last_invalidation': self.last_invalidation}
