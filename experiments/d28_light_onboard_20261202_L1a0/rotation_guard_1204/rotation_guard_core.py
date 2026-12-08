"""회전·곡선 주행의 차체 이동 영역 검사(순수 계산부, ROS 불필요).

학습 메모
- "이동 영역(swept area)": 명령 (v, w)를 지연 시간 + 감속 시간 동안 따라갔을 때 차체 사각형이 지나가는 곳.
- 지금 차체가 차지한 곳을 뺀 '새로 들어갈 곳'의 모든 점이 **현재 LiDAR 관측으로 비어 있음**이 확인돼야 통과한다.
- 확인 못 함(후방 사각, 무효 거리 0/inf/nan, 가림, 최소 거리 안쪽)은 안전이 아니라 '모름'이고, 모름은 차단이다.
- 비용지도와 Depth는 **막는 근거로만** 쓴다. 지금 local costmap은 모르는 칸을 빈 칸(0)으로 두기 때문에
  비용지도의 0은 비어 있다는 증거가 아니다. Depth는 앞만 보고 바닥·낮은 곳 사각이 있어 같은 이유로 지우지 않는다.
- 후진(v<0)은 계산 전에 무조건 차단한다.
"""
import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Params:
    half_len: float = 0.161        # 실차 외형 0.322 x 0.22 의 절반(회전 중심 = base 원점, 바퀴 중심)
    half_wid: float = 0.11
    margin: float = 0.05           # 센서 오차 0.02 + 미끄러짐/회전 중심 이동 0.03 (추정값, 실측 아님)
    delay_s: float = 0.45          # 명령 만료 0.25 + 정지 반응 0.2 (추정값). 180 ms 지연 포함 여유
    decel_v: float = 0.5           # velocity_smoother max_decel
    decel_w: float = 1.5
    slip_gain: float = 1.3         # 실제 회전/이동이 명령보다 클 수 있다고 보는 배수(추정값)
    laser_x: float = 0.103
    laser_y: float = 0.0
    fov_half: float = math.radians(110.0)
    min_valid_range: float = 0.05  # T-mini Plus 데이터시트 최소 거리(드라이버 range_min 0.01 은 쓰지 않음)
    range_tol: float = 0.02        # 거리 오차(데이터시트 ±20 mm)
    grid: float = 0.02             # 검사 점 간격
    v_eps: float = 0.005
    w_eps: float = 0.02
    max_v: float = 0.15
    max_w: float = 0.45


def trajectory(v, w, p):
    """지연 동안 등속 + 감속 구간을 따라간 자세 목록 [(x, y, th), ...]. 첫 원소는 현재 자세."""
    v, w = v * p.slip_gain, w * p.slip_gain
    t_dec = max(abs(v) / p.decel_v, abs(w) / p.decel_w)
    # 감속 구간의 이동량은 등속 t_dec/2 와 같다.
    total = p.delay_s + t_dec / 2.0
    r_far = math.hypot(p.half_len + p.margin, p.half_wid + p.margin)
    n = max(1, int(math.ceil(total * (abs(v) + abs(w) * r_far) / p.grid)))
    x = y = th = 0.0
    out = [(0.0, 0.0, 0.0)]
    dt = total / n
    for _ in range(n):
        x += v * math.cos(th + w * dt / 2.0) * dt
        y += v * math.sin(th + w * dt / 2.0) * dt
        th += w * dt
        out.append((x, y, th))
    return out


def footprint_points(p, margin):
    """여유를 더한 차체 사각형 안쪽을 격자 점으로(가장자리 포함)."""
    hl, hw = p.half_len + margin, p.half_wid + margin
    xs = np.linspace(-hl, hl, int(math.ceil(2 * hl / p.grid)) + 1)
    ys = np.linspace(-hw, hw, int(math.ceil(2 * hw / p.grid)) + 1)
    gx, gy = np.meshgrid(xs, ys)
    return np.column_stack([gx.ravel(), gy.ravel()])


def required_points(v, w, p):
    """새로 들어갈 영역의 점(현재 base 좌표). 지금 차체 안쪽(여유 제외)은 로봇 자신이므로 뺀다."""
    base = footprint_points(p, p.margin)
    parts = []
    for x, y, th in trajectory(v, w, p):
        c, s = math.cos(th), math.sin(th)
        parts.append(np.column_stack([x + c * base[:, 0] - s * base[:, 1], y + s * base[:, 0] + c * base[:, 1]]))
    pts = np.vstack(parts)
    # 격자 단위로 중복 제거
    pts = np.unique(np.round(pts / (p.grid / 2.0)).astype(np.int64), axis=0) * (p.grid / 2.0)
    inside = (np.abs(pts[:, 0]) <= p.half_len) & (np.abs(pts[:, 1]) <= p.half_wid)
    return pts[~inside]


def classify_with_scan(pts, ranges, angle_min, angle_inc, range_max, p):
    """각 점을 'free' / 'occupied' / 'unobserved' 사유로 분류한다. 반환: dict 사유→점 개수."""
    r = np.asarray(ranges, dtype=float)
    n = len(r)
    dx, dy = pts[:, 0] - p.laser_x, pts[:, 1] - p.laser_y
    d = np.hypot(dx, dy)
    b = np.arctan2(dy, dx)
    half = np.arctan2(p.grid / 2.0, np.maximum(d, 1e-3))   # 점 한 칸이 차지하는 각도의 절반
    counts = dict(free=0, occupied=0, blind_angle=0, too_near=0, invalid_range=0, occluded=0, no_beam=0)
    valid = np.isfinite(r) & (r >= p.min_valid_range) & (r <= range_max)
    for k in range(len(pts)):
        if d[k] < p.min_valid_range + p.range_tol:
            counts['too_near'] += 1
            continue
        if abs(b[k]) + half[k] > p.fov_half:
            counts['blind_angle'] += 1
            continue
        i0 = int(math.floor((b[k] - half[k] - angle_min) / angle_inc))
        i1 = int(math.ceil((b[k] + half[k] - angle_min) / angle_inc))
        if i0 < 0 or i1 >= n:
            counts['no_beam'] += 1
            continue
        seg, ok = r[i0:i1 + 1], valid[i0:i1 + 1]
        # 유효 표본 중 하나라도 점 거리 부근에 반사가 있으면 점유(무효 표본이 섞여 있어도 점유가 우선)
        if np.any(ok & (np.abs(seg - d[k]) <= p.range_tol + p.grid / 2.0)):
            counts['occupied'] += 1
        elif not np.all(ok):
            counts['invalid_range'] += 1
        elif np.all(seg > d[k] + p.range_tol):
            counts['free'] += 1
        else:
            counts['occluded'] += 1
    return counts


def scan_hits(pts, ranges, angle_min, angle_inc, range_max, p):
    """관측된 장애물 반사점이 이동 영역에 있는지(분석·사유 표시용). 반환: 반사점 개수."""
    r = np.asarray(ranges, dtype=float)
    ok = np.isfinite(r) & (r >= p.min_valid_range) & (r <= range_max)
    ang = angle_min + angle_inc * np.arange(len(r))
    hx = p.laser_x + r[ok] * np.cos(ang[ok])
    hy = p.laser_y + r[ok] * np.sin(ang[ok])
    return points_in(pts, np.column_stack([hx, hy]), p)


def points_in(area, obstacles, p):
    """장애물 점들 중 이동 영역(area 점에서 grid 이내)에 들어온 개수. 차체 안쪽 점은 자기 반사로 보고 뺀다."""
    if len(obstacles) == 0 or len(area) == 0:
        return 0
    ob = np.asarray(obstacles, dtype=float)[:, :2]
    inside = (np.abs(ob[:, 0]) < p.half_len - 0.01) & (np.abs(ob[:, 1]) < p.half_wid - 0.01)
    ob = ob[~inside]
    lo, hi = area.min(0) - p.grid, area.max(0) + p.grid
    ob = ob[np.all((ob >= lo) & (ob <= hi), axis=1)]
    if len(ob) == 0:
        return 0
    d2 = ((ob[:, None, :] - area[None, :, :]) ** 2).sum(-1)
    return int(np.sum(d2.min(1) <= p.grid ** 2))


def command_class(v, w, p):
    if not (math.isfinite(v) and math.isfinite(w)):
        return 'nonfinite'
    if abs(v) <= p.v_eps and abs(w) <= p.w_eps:
        return 'zero'
    if v < -p.v_eps:
        return 'reverse'
    if abs(w) <= p.w_eps:
        return 'straight'
    return 'rotate' if abs(v) <= p.v_eps else 'curve'


@dataclass
class Inputs:
    """판정 한 번에 쓰는 입력 묶음. 나이(age)는 초, None 은 '받은 적 없음'."""
    scan: tuple = None             # (ranges, angle_min, angle_inc, range_max)
    scan_age: float = None
    depth_pts: object = None       # base 좌표 (N,2)
    depth_age: float = None
    costmap_pts: object = None     # base 좌표의 치명 칸 중심 (N,2)
    costmap_age: float = None
    tf_age: float = None           # odom→base TF 나이
    laser_tf_ok: bool = False      # 정적 TF의 LiDAR 위치가 설정값과 일치


LIMITS = dict(scan=0.30, depth=0.50, costmap=1.0, tf=0.30)


def input_fault(i):
    """입력이 없거나 오래됐거나 TF가 틀리면 사유 문자열, 정상이면 None. 음수 나이(미래 시각)도 거부한다."""
    for name, age in (('scan', i.scan_age), ('depth', i.depth_age), ('costmap', i.costmap_age), ('tf', i.tf_age)):
        if age is None:
            return f'{name}:NO_DATA'
        if not -0.05 <= age <= LIMITS[name]:
            return f'{name}:STALE'
    if not i.laser_tf_ok:
        return 'tf:LASER_MISMATCH'
    if i.scan is None or i.depth_pts is None or i.costmap_pts is None:
        return 'input:MISSING'
    return None


def decide(v, w, inputs, p=Params()):
    """반환 (v_out, w_out, 사유, 상세). 통과는 입력 명령 그대로, 그 외에는 (0, 0)."""
    cls = command_class(v, w, p)
    if cls == 'zero':
        return 0.0, 0.0, 'zero', {}
    if cls in ('nonfinite', 'reverse'):
        return 0.0, 0.0, f'block:{cls}', {}
    if v > p.max_v + 1e-6 or abs(w) > p.max_w + 1e-6:
        return 0.0, 0.0, 'block:over_limit', {}
    if cls == 'straight':
        # 직진은 기존 collision_monitor 전방 정지 영역의 담당(이 후보의 검사 범위 밖). |w|<=w_eps 는 0 으로 만든다.
        return max(v, 0.0), 0.0, 'pass:straight_not_checked', {}
    v = max(v, 0.0)                    # 영점 부근의 작은 음수 선속도도 내보내지 않는다(후진 금지)
    fault = input_fault(inputs)
    if fault:
        return 0.0, 0.0, f'block:{fault}', {}
    area = required_points(v, w, p)
    ranges, amin, ainc, rmax = inputs.scan
    detail = dict(required=len(area), costmap_hits=points_in(area, inputs.costmap_pts, p),
                  depth_hits=points_in(area, inputs.depth_pts, p), scan_hits=scan_hits(area, ranges, amin, ainc, rmax, p))
    for key in ('costmap_hits', 'depth_hits', 'scan_hits'):
        if detail[key]:
            return 0.0, 0.0, 'block:obstacle_' + key.split('_')[0], detail
    counts = classify_with_scan(area, ranges, amin, ainc, rmax, p)
    detail.update(counts)
    if counts['free'] == len(area):
        return v, w, 'pass:observed_free', detail
    if counts['occupied']:
        return 0.0, 0.0, 'block:obstacle_scan', detail
    worst = max(('blind_angle', 'invalid_range', 'occluded', 'too_near', 'no_beam'), key=lambda k: counts[k])
    return 0.0, 0.0, f'block:unobserved_{worst}', detail
