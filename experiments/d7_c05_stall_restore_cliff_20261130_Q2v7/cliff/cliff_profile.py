"""계단·추락 위험 판정 — 광선 기반 바닥 기대값 비교(ROS 없음, SIM·오프라인 후보).

[원리]
  카메라의 위치·자세(base_footprint 기준)와 바닥 높이를 알면, 각 화소 광선이 **바닥에 닿았어야 하는 지점과 거리**를 미리 계산할 수 있다.
  실제 측정값을 그 기대값과 비교해 화소(광선)마다 분류한다.
    GROUND  : 측정 지점 높이가 바닥 ±ground_tol
    BELOW   : 바닥보다 drop_threshold 이상 낮음(광선이 바닥 자리를 지나 더 멀리 갔다 → 낙차·내려가는 계단·거울상)
    ABOVE   : 바닥보다 raise_threshold 이상 높음(광선이 바닥에 닿기 전에 막혔다 → 올라가는 계단·장애물)
    MID     : 그 사이(판단 보류)
    INVALID : 측정 없음(NaN·inf·측정 범위 밖) — **바닥으로 치지 않는다**
  이렇게 하면 '점이 없는 곳'을 바닥으로 오해하지 않는다: 바닥을 봤어야 하는 광선이 아무것도 돌려주지 않으면 그 칸은 INVALID다.
  높은 물체는 반대로 **측정 지점**의 칸에서도 센다: 장애물 앞면을 맞힌 광선은 '바닥에 닿았어야 하는 곳'이 장애물 뒤(검사 범위 밖일 수
  있음)라서, 기대 칸만 보면 놓친다(합성 시험에서 확인). 측정 지점 칸에 ABOVE가 min_rays 이상이면 그 칸을 RAISED로 본다.
  광선을 '바닥에 닿았어야 하는 지점'의 칸(좌우 lane × 거리 bin)에 모아 칸 상태를 정하고, lane마다 가까운 칸부터 훑는다.

[출력 상태] — 기존 Safety Gate의 cliff 입력(cliff-observation/0-sim)과 같은 3값
  GROUND_OBSERVED : 모든 lane이 사각지대 끝부터 required_m까지 바닥. **주행 허가가 아니라** '이 범위에서 위험을 보지 못함'
  CLIFF_CANDIDATE : 어느 lane에서든 바닥보다 낮은 면
  UNKNOWN         : 그 밖의 모든 경우(올라가는 계단·장애물, 무효 측정, 시야 부족, 보정 의심 등). 안전으로 간주하지 않는다.
  classification 필드로 이유를 구분한다.
  GROUND_LOST_AHEAD: 바닥이 보이다가 그 뒤 광선이 돌아오지 않음. 낭떠러지·내려가는 계단·유리·흡수면이 모두 같은 모양이라 구분하지
  않는다. 상태는 UNKNOWN(전진 veto)이며, 보수적으로 costmap 의심 지점에도 포함한다.

[한계 — 반드시 함께 전달]
  - 카메라 아래의 가까운 영역(사각지대, 시뮬 기준 약 0.36 m 이내)은 볼 수 없다. 이 모듈은 그 영역을 판정하지 않는다.
  - 낮은 카메라에서는 내려가는 계단의 아래 단이 가려진다. 계단 경사(단 높이/디딤판)가 모서리를 넘는 광선의 기울기보다 급하면
    아랫단에 광선이 닿지 않아 '바닥이 사라짐'(GROUND_LOST_AHEAD, UNKNOWN)으로만 보인다. 계단과 낙차·유리를 구분하지 못한다.
  - 거울·광택 바닥의 반사상은 실제 구멍과 깊이만으로 구분할 수 없다. 보수적으로 CLIFF_CANDIDATE 또는 UNKNOWN이 된다.
  - 유리는 대개 측정이 없거나(INVALID) 뒤의 물체가 보인다. 유리 바닥 너머의 낮은 면은 낙차로, 유리 위가 바닥처럼 보이는 경우는 구분 못 한다.
  - 문턱값은 시뮬 기하에서 정한 후보 값이며 실제 센서·제동거리로 검증되지 않았다.

좌표: base_footprint(x 앞, y 왼쪽, z 위) [m]. 영상: optical(x 오른쪽, y 아래, z 앞), 깊이 d는 optical z [m]. 각 [rad].
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass

import numpy as np

CONTRACT = 'cliff-observation/1-candidate'
GROUND, BELOW, ABOVE, MID, INVALID = range(5)
RAY_NAMES = ('ground', 'below', 'above', 'mid', 'invalid')


@dataclass(frozen=True)
class Params:
    floor_z: float = 0.0              # base_footprint 좌표에서 바닥의 z. 시뮬 모델은 -0.044, 실차는 보정값 필요
    ground_tol: float = 0.025         # 바닥으로 볼 높이 오차
    drop_threshold: float = 0.05      # 이보다 낮으면 BELOW (LIMO 바퀴 반지름 약 0.045보다 약간 큼)
    raise_threshold: float = 0.04     # 이보다 높으면 ABOVE
    near_clip: float = 0.2            # 센서 유효 거리(깊이)
    far_clip: float = 3.0
    half_width: float = 0.19          # 검사 통로 반폭(차체 반폭 0.115 + 여유)
    lanes: int = 3
    bin_m: float = 0.1                # 거리 칸 길이
    required_m: float = 0.8           # GROUND_OBSERVED에 필요한 바닥 확인 거리(base x). 속도·제동거리로 다시 정해야 함
    min_rays: int = 8                 # 칸을 판정하는 데 필요한 최소 광선 수
    drop_frac: float = 0.2            # 칸에서 BELOW 비율이 이 이상이면 DROP(위험 우선: 낮게 설정)
    raise_frac: float = 0.3
    invalid_frac: float = 0.3
    ground_frac: float = 0.8
    stride: int = 2                   # 화소 간격(계산량)
    calib_offset_m: float = 0.015     # 가까운 바닥의 높이 중앙값이 이보다 어긋나면 보정 의심
    calib_slope: float = 0.035        # 가까운 바닥의 x 기울기(rad 근사, 약 2°) 한계
    level_gap_m: float = 0.06         # 서로 다른 '단'으로 볼 최소 높이 차

    def __post_init__(self):
        vals = [v for v in asdict(self).values()]
        if not all(math.isfinite(float(v)) for v in vals):
            raise ValueError('parameters must be finite')
        if not (0 < self.ground_tol < self.drop_threshold and self.ground_tol < self.raise_threshold and 0 < self.near_clip < self.far_clip
                and self.half_width > 0 and self.lanes >= 1 and self.bin_m > 0 and self.min_rays >= 1 and self.stride >= 1
                and 0 < self.drop_frac <= 1 and 0 < self.raise_frac <= 1 and 0 < self.invalid_frac <= 1 and 0.5 < self.ground_frac <= 1):
            raise ValueError('inconsistent parameters')


@dataclass(frozen=True)
class Camera:
    fx: float
    fy: float
    cx: float
    cy: float
    rotation: np.ndarray              # optical → base (3×3)
    translation: np.ndarray           # base에서 카메라 위치 [m]


def rotation_from_pitch(pitch_down: float, roll: float = 0.0) -> np.ndarray:
    """앞을 보는 카메라가 아래로 pitch_down만큼 숙인 경우의 optical→base 회전. roll은 광축 기준."""
    c, s = math.cos(pitch_down), math.sin(pitch_down)
    forward = np.array([c, 0.0, -s])
    right = np.array([0.0, -1.0, 0.0])
    down = np.cross(forward, right)                  # optical y(아래) = z × x
    cr, sr = math.cos(roll), math.sin(roll)
    x_axis = cr * right + sr * down
    y_axis = -sr * right + cr * down
    return np.column_stack((x_axis, y_axis, forward))


def expected_floor(cam: Camera, shape, p: Params):
    """각 화소(stride 간격)의 광선 방향과 '바닥에 닿았어야 하는' 깊이·base 좌표."""
    h, w = shape
    v, u = np.mgrid[0:h:p.stride, 0:w:p.stride]
    rays = np.stack(((u - cam.cx) / cam.fx, (v - cam.cy) / cam.fy, np.ones_like(u, dtype=float)), axis=-1)
    d = rays @ np.asarray(cam.rotation, dtype=float).T                   # base에서의 방향(깊이 1당)
    t = np.asarray(cam.translation, dtype=float)
    with np.errstate(divide='ignore', invalid='ignore'):
        s = np.where(d[..., 2] < -1e-9, (p.floor_z - t[2]) / d[..., 2], np.inf)
    hit = np.isfinite(s) & (s >= p.near_clip) & (s <= p.far_clip)
    safe = np.where(hit, s, 0.0)
    point = t + safe[..., None] * d
    return d, t, hit, point


def bin_edges(point, hit, p: Params):
    """통로 안에서 바닥이 보이기 시작하는 거리(사각지대 끝)부터 required_m까지의 거리 칸 경계."""
    inside = hit & (np.abs(point[..., 1]) <= p.half_width) & (point[..., 0] > 0)
    if not inside.any():
        return None
    start = float(point[..., 0][inside].min())
    if start >= p.required_m:
        return None
    n = int(math.ceil((p.required_m - start) / p.bin_m - 1e-9))
    return np.linspace(start, p.required_m, max(n, 1) + 1)


def classify_rays(depth, d, t, p: Params):
    """화소별 측정 분류와 측정 지점(base). depth는 stride를 적용한 2차원 배열 [m]."""
    valid = np.isfinite(depth) & (depth >= p.near_clip) & (depth <= p.far_clip)
    point = t + np.where(valid, depth, 0.0)[..., None] * d
    height = point[..., 2] - p.floor_z
    cls = np.full(depth.shape, INVALID, dtype=np.int8)
    cls[valid] = MID
    cls[valid & (np.abs(height) <= p.ground_tol)] = GROUND
    cls[valid & (height < -p.drop_threshold)] = BELOW
    cls[valid & (height > p.raise_threshold)] = ABOVE
    return cls, point, height


def bin_status(counts, p: Params) -> str:
    n = int(sum(counts))
    if n < p.min_rays:
        return 'NO_COVERAGE'
    if counts[BELOW] / n >= p.drop_frac:             # 위험 쪽을 먼저 본다
        return 'DROP'
    if counts[ABOVE] / n >= p.raise_frac:
        return 'RAISED'
    if counts[INVALID] / n >= p.invalid_frac:
        return 'INVALID'
    if counts[GROUND] / n >= p.ground_frac:
        return 'GROUND'
    return 'MIXED'


def flat_levels(x, h, p: Params, x_step=0.04, flat_std=0.012, min_points=6):
    """평평한 수평면(단)의 높이 목록. x 구간별로 높이가 거의 일정한 구간만 '수평면'으로 보고, 높이 차가 level_gap 이상이면 다른 단."""
    levels = []
    if len(x) == 0:
        return levels
    keys = np.floor(x / x_step).astype(int)
    for k in np.unique(keys):
        hs = h[keys == k]
        if len(hs) >= min_points and float(np.std(hs)) <= flat_std:
            levels.append(float(np.median(hs)))
    merged = []
    for v in sorted(levels, key=abs):
        if all(abs(v - m) >= p.level_gap_m for m in merged):
            merged.append(v)
    return merged


def calibration_check(point, height, cls, edges, p: Params, usable_to):
    """사각지대 끝 바로 앞의 바닥 광선으로 외부 보정(높이·기울기)이 맞는지 본다. 바닥 근처 점이 거의 없으면 판단하지 않는다.

    usable_to(lane별 x 상한): 높은 물체·낙차가 있는 칸부터는 쓰지 않는다(장애물 아랫부분을 맞힌 점이 기울기처럼 보이는 것을 막는다)."""
    x, y = point[..., 0], point[..., 1]
    lane_edges = np.linspace(-p.half_width, p.half_width, p.lanes + 1)
    lane = np.clip(np.searchsorted(lane_edges, y, side='right') - 1, 0, p.lanes - 1)
    limit = np.asarray(usable_to, dtype=float)[lane]
    near = ((cls == GROUND) | (cls == MID)) & (x >= edges[0]) & (x <= np.minimum(edges[0] + 0.3, limit)) \
        & (np.abs(y) <= p.half_width)
    if near.sum() < 4 * p.min_rays:
        return {'checked': False}
    hs, xs = height[near], x[near]
    offset = float(np.median(hs))
    slope = float(np.polyfit(xs, hs, 1)[0]) if np.ptp(xs) > 0.05 else 0.0
    return {'checked': True, 'offset_m': round(offset, 4), 'slope': round(slope, 4),
            'suspect': abs(offset) > p.calib_offset_m or abs(slope) > p.calib_slope}


def observe(depth_m: np.ndarray, cam: Camera, p: Params = Params()) -> dict:
    """깊이 영상 1장 → 관측 dict. depth_m은 [m], NaN/inf/0/범위 밖은 무효."""
    depth_m = np.asarray(depth_m, dtype=float)
    if depth_m.ndim != 2 or depth_m.size == 0:
        raise ValueError('depth image must be 2-D')
    if not (cam.fx > 0 and cam.fy > 0 and np.isfinite(cam.rotation).all() and np.isfinite(cam.translation).all()):
        raise ValueError('invalid camera')
    out = {'contract': CONTRACT, 'state': 'UNKNOWN', 'classification': 'INSUFFICIENT_VIEW', 'hazard_x_m': None,
           'blind_to_x_m': None, 'required_x_m': p.required_m, 'lanes': [], 'levels_m': {'raised': [], 'lowered': []},
           'calibration': {'checked': False}}
    d, t, hit, expected = expected_floor(cam, depth_m.shape, p)
    edges = bin_edges(expected, hit, p)
    if edges is None:
        return out                                                      # 바닥을 볼 수 없는 자세
    out['blind_to_x_m'] = round(float(edges[0]), 3)
    depth = depth_m[::p.stride, ::p.stride]
    cls, point, height = classify_rays(depth, d, t, p)
    ex, ey = expected[..., 0], expected[..., 1]
    lane_edges = np.linspace(-p.half_width, p.half_width, p.lanes + 1)
    nbins = len(edges) - 1
    in_corridor = hit & (np.abs(ey) <= p.half_width) & (ex >= edges[0]) & (ex <= edges[-1])
    bin_index = np.clip(np.searchsorted(edges, ex, side='right') - 1, 0, nbins - 1)
    lane_index = np.clip(np.searchsorted(lane_edges, ey, side='right') - 1, 0, p.lanes - 1)
    flat = (lane_index * nbins + bin_index)[in_corridor] * 5 + cls[in_corridor]
    table = np.bincount(flat, minlength=p.lanes * nbins * 5).reshape(p.lanes, nbins, 5)
    # 측정 지점 기준의 높은 물체: 장애물 앞면을 맞힌 광선은 기대 칸이 범위 밖일 수 있으므로 측정 위치로도 센다.
    mx, my = point[..., 0], point[..., 1]
    raised_here = (cls == ABOVE) & (np.abs(my) <= p.half_width) & (mx >= edges[0] - p.bin_m / 2) & (mx <= edges[-1])
    m_bin = np.clip(np.searchsorted(edges, mx, side='right') - 1, 0, nbins - 1)
    m_lane = np.clip(np.searchsorted(lane_edges, my, side='right') - 1, 0, p.lanes - 1)
    raised_table = np.bincount((m_lane * nbins + m_bin)[raised_here], minlength=p.lanes * nbins).reshape(p.lanes, nbins)
    ends, hazard, usable_to = [], [], []
    for lane in range(p.lanes):
        statuses = [bin_status(table[lane, j], p) for j in range(nbins)]
        statuses = ['RAISED' if raised_table[lane, j] >= p.min_rays and s != 'DROP' else s for j, s in enumerate(statuses)]
        blocked = next((j for j, s in enumerate(statuses) if s in ('RAISED', 'DROP')), None)
        usable_to.append(float(edges[-1] if blocked is None else edges[blocked]))
        first_bad = next((j for j, s in enumerate(statuses) if s != 'GROUND'), None)
        ground_to = float(edges[-1] if first_bad is None else edges[first_bad])
        # 첫 비바닥 칸 뒤에도 낙차가 보이면 놓치지 않는다(무효 칸 뒤의 낮은 면 = 모서리 너머 그림자 + 아래 단)
        drops = [j for j, s in enumerate(statuses) if s == 'DROP']
        end = 'GROUND' if first_bad is None else statuses[first_bad]
        raised = next((j for j, s in enumerate(statuses) if s == 'RAISED'), None)
        if drops:
            end = 'DROP'
            hazard.append(float(edges[first_bad if first_bad is not None else drops[0]]))
        elif raised is not None:                                    # 앞쪽 칸이 MIXED여도 뒤의 높은 물체를 보고한다
            end = 'RAISED'
            hazard.append(ground_to)
        elif end == 'INVALID' and first_bad > 0:                    # 바닥이 보이다가 끊김: 낙차·계단·유리 의심
            end = 'GROUND_LOST'
            hazard.append(ground_to)
        ends.append(end)
        out['lanes'].append({'y_m': [round(float(lane_edges[lane]), 3), round(float(lane_edges[lane + 1]), 3)],
                             'ground_to_x_m': round(ground_to, 3), 'end': end, 'bins': statuses})
    calib = calibration_check(point, height, cls, edges, p, usable_to)
    out['calibration'] = calib
    # 단(수평면) 찾기: 측정 지점이 통로 안에 있는 높은/낮은 면
    measured = (np.abs(my) <= p.half_width) & (mx > 0) & (mx <= p.required_m + 1.0)
    for key, mask in (('raised', measured & (cls == ABOVE)), ('lowered', measured & (cls == BELOW))):
        out['levels_m'][key] = [round(v, 3) for v in flat_levels(mx[mask], height[mask], p)]
    counts = table.sum(axis=(0, 1))
    total = int(counts.sum())
    out['ray_fraction'] = {n: round(float(counts[i]) / total, 3) if total else 0.0 for i, n in enumerate(RAY_NAMES)}
    reflective = total > 0 and counts[INVALID] / total >= p.invalid_frac / 2 and counts[BELOW] > 0 and not out['levels_m']['lowered']
    if 'DROP' in ends:
        out['state'] = 'CLIFF_CANDIDATE'
        out['classification'] = ('REFLECTIVE_OR_DROP' if reflective else
                                 'STAIRS_DOWN' if len(out['levels_m']['lowered']) >= 2 else 'DROP_OR_STAIRS_DOWN')
    elif calib.get('suspect'):
        out['classification'] = 'CALIBRATION_SUSPECT'
    elif 'RAISED' in ends:
        out['classification'] = 'STAIRS_UP' if len(out['levels_m']['raised']) >= 2 else 'RAISED_OBSTACLE_OR_STEP_UP'
    elif all(e == 'GROUND' for e in ends):
        out['state'], out['classification'] = 'GROUND_OBSERVED', 'FLOOR'
    elif 'GROUND_LOST' in ends:
        out['classification'] = 'REFLECTIVE_OR_DROP' if counts[BELOW] > 0 else 'GROUND_LOST_AHEAD'
    elif 'INVALID' in ends:
        out['classification'] = 'REFLECTIVE_OR_DROP' if counts[BELOW] > 0 else 'INVALID_MEASUREMENT'
    elif 'NO_COVERAGE' in ends:
        out['classification'] = 'INSUFFICIENT_VIEW'
    else:
        out['classification'] = 'MIXED_SURFACE'
    out['hazard_x_m'] = round(min(hazard), 3) if hazard else None
    return out


def hazard_points(result: dict, p: Params, spacing=0.02, z=0.1):
    """Costmap에 '표시만' 할 위험 지점(base, N×3). DROP/RAISED/GROUND_LOST lane의 첫 위험 거리에 가로선으로 놓는다.

    UNKNOWN 영역은 costmap 점으로 바꾸지 않는다(장애물이 아니라 '모름'이며, 정지 판단은 Safety Gate의 veto가 맡는다).
    z는 장애물 층의 높이 필터를 통과시키기 위한 표시 높이이지 실제 높이가 아니다."""
    points = []
    for lane in result.get('lanes', []):
        if lane['end'] not in ('DROP', 'RAISED', 'GROUND_LOST'):
            continue
        y0, y1 = lane['y_m']
        x = lane['ground_to_x_m']
        for y in np.arange(y0, y1 + 1e-9, spacing):
            points.append((x, float(y), z))
    return np.array(points, dtype=np.float32).reshape(-1, 3)


def to_sim_contract(result: dict, source_stamp: float) -> dict:
    """기존 Safety Gate의 cliff-observation/0-sim 입력으로 변환(**SIM 전용**). GROUND_OBSERVED/CLIFF/UNKNOWN을 그대로 옮긴다."""
    state = result['state']
    msg = {'contract': 'cliff-observation/0-sim', 'state': state, 'reason': result['classification']}
    if state != 'UNKNOWN':
        msg['source_stamp'] = source_stamp
    if state == 'CLIFF_CANDIDATE':
        msg['nearest_drop_x_m'] = result['hazard_x_m']
    return msg
