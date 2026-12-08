"""[d47] 모델에 종속되지 않는 오프라인 경로 평가기(numpy 만 사용, ROS·Alpamayo import 없음).

시스템 역할: 어떤 계획기든(VLA, Nav2, 사람) 낸 '로봇 기준 자세 열'을 같은 시각의 센서 증거로 검사해
VALID / 거부(운동학·충돌·관측 부족) / 평가 불가 로 나눈다. 속도 명령을 만들지 않는다.

핵심 원리
  1. 점 사이를 촘촘히 보간해 차체 사각형이 지나가는 영역(swept footprint)을 만든다.
  2. 그 영역에 장애물 점이 있으면 충돌, 센서가 '비어 있음'을 확인한 적 없는 칸이 있으면 관측 부족이다.
     둘 다 점수를 깎는 것이 아니라 거부한다. '모름'을 '비었음'으로 바꾸지 않는다.
  3. 재사용: 관측 부족을 거부로 보는 원칙과 팽창 차체 0.38×0.28 m 는 C1 Edge Collision Guard 후보와 같다.
     C1 은 '지금 명령 속도에서 멈출 때까지'를 보는 실시간 안전 계층이고, 이 평가기는 '제안된 경로 전체'를 본다.

좌표: base_footprint, x 전방[m], y 왼쪽[m], yaw 반시계[rad].
"""
import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Config:
    body_half_x: float = 0.161          # LIMO Pro 공식 외형 322 × 220 mm
    body_half_y: float = 0.110
    margin: float = 0.030               # 팽창 후 0.382 × 0.280 m
    step_m: float = 0.02
    step_rad: float = math.radians(5)
    arc_tol: float = math.radians(15)
    max_jump: float = 0.75
    scan_age: float = 0.25
    depth_age: float = 0.50
    free_memory: float = 3.0            # 비어 있음 확인을 기억하는 시간[s]. 0 이면 현재 scan 만
    ray_gap: float = 0.03               # 반사점 바로 앞 이만큼은 비었다고 하지 않는다
    cell: float = 0.05
    start_slack: float = 0.01

    @property
    def half(self):
        return self.body_half_x + self.margin, self.body_half_y + self.margin


@dataclass
class Scan:
    age: float                          # 평가 시각 - 수신 시각[s]
    pose: tuple                         # 이 scan 시점의 '레이저' 자세를 평가 시각 로봇 좌표로 (x, y, yaw)
    angle_min: float
    angle_inc: float
    ranges: np.ndarray                  # 무효 광선은 NaN
    range_min: float = 0.05


@dataclass
class Snapshot:
    scans: list                         # 오래된 것 → 최신. 마지막이 현재 scan
    depth_xy: np.ndarray                # 평가 시각 로봇 좌표의 깊이 장애물 점 [N,2]
    depth_age: float
    static_free: object = None          # 감도 분석용: f(xy[N,2]) -> bool[N] (정적 지도에서 빈 칸)
    static_occupied: object = None      # 보고용: 정적 지도 점유 점 [M,2]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def interpolate(waypoints, cfg):
    """원점 자세에서 시작해 waypoint [x,y,yaw] 를 지나는 촘촘한 자세 열과 운동 특성을 만든다."""
    samples = [(0.0, 0.0, 0.0)]
    info = {'reverse': False, 'jump': False, 'rotation_rad': 0.0, 'length_m': 0.0, 'turn_in_place': 0}
    prev = (0.0, 0.0, 0.0)

    def rotate(x, y, a, b):
        d = wrap(b - a)
        n = max(1, math.ceil(abs(d) / cfg.step_rad))
        samples.extend((x, y, a + d * k / n) for k in range(1, n + 1))
        info['rotation_rad'] += abs(d)

    for x, y, yaw in (tuple(map(float, w)) for w in waypoints):
        dx, dy = x - prev[0], y - prev[1]
        d = math.hypot(dx, dy)
        info['length_m'] += d
        info['jump'] |= d > cfg.max_jump
        if d < 0.02:                                   # 제자리 회전
            rotate(x, y, prev[2], yaw)
        else:
            chord = math.atan2(dy, dx)
            mean = prev[2] + wrap(yaw - prev[2]) / 2
            turn = wrap(yaw - prev[2])
            if abs(wrap(chord - mean)) <= cfg.arc_tol:  # 전진하는 호: 위치·yaw 를 함께 선형 보간
                n = max(1, math.ceil(d / cfg.step_m), math.ceil(abs(turn) / cfg.step_rad))
                samples.extend((prev[0] + dx * k / n, prev[1] + dy * k / n, prev[2] + turn * k / n) for k in range(1, n + 1))
                info['rotation_rad'] += abs(turn)
            elif abs(wrap(chord + math.pi - mean)) <= cfg.arc_tol:   # 차체 뒤로 가는 구간
                info['reverse'] = True
                n = max(1, math.ceil(d / cfg.step_m))
                samples.extend((prev[0] + dx * k / n, prev[1] + dy * k / n, prev[2] + turn * k / n) for k in range(1, n + 1))
            else:                                       # 차동 구동: 제자리 회전 → 직진 → 제자리 회전
                rotate(prev[0], prev[1], prev[2], chord)
                info['turn_in_place'] += 1
                n = max(1, math.ceil(d / cfg.step_m))
                samples.extend((prev[0] + dx * k / n, prev[1] + dy * k / n, chord) for k in range(1, n + 1))
                rotate(x, y, chord, yaw)
        prev = (x, y, yaw)
    return np.array(samples), info


def rect_distance(points, poses, half):
    """각 자세의 차체 사각형에서 각 점까지의 부호 거리[S,N]. 음수는 사각형 안."""
    c, s = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
    dx = points[None, :, 0] - poses[:, 0:1]
    dy = points[None, :, 1] - poses[:, 1:2]
    qx = np.abs(c * dx + s * dy) - half[0]
    qy = np.abs(-s * dx + c * dy) - half[1]
    outside = np.hypot(np.maximum(qx, 0), np.maximum(qy, 0))
    return outside + np.minimum(np.maximum(qx, qy), 0)


def scan_points(scan):
    ang = scan.angle_min + scan.angle_inc * np.arange(len(scan.ranges))
    ok = np.isfinite(scan.ranges)
    x, y, yaw = scan.pose
    return np.stack([x + scan.ranges[ok] * np.cos(yaw + ang[ok]), y + scan.ranges[ok] * np.sin(yaw + ang[ok])], 1)


def seen_free(cells, scans, gap=0.03):
    """cells[N,2] 가운데 광선이 그 칸 너머까지 지나가 '비어 있음'을 확인한 칸."""
    free = np.zeros(len(cells), bool)
    for scan in scans:
        x, y, yaw = scan.pose
        dx, dy = cells[:, 0] - x, cells[:, 1] - y
        dist = np.hypot(dx, dy)
        bearing = np.arctan2(dy, dx) - yaw
        bearing = np.arctan2(np.sin(bearing), np.cos(bearing))
        k = np.rint((bearing - scan.angle_min) / scan.angle_inc).astype(int)
        inside = (k >= 0) & (k < len(scan.ranges))          # 시야각 밖(후방 약 140°)은 관측 없음
        r = np.full(len(cells), np.nan)
        r[inside] = scan.ranges[k[inside]]
        with np.errstate(invalid='ignore'):
            free |= (dist >= scan.range_min) & (r > dist + gap)
    return free


def swept_cells(poses, cfg):
    """팽창 차체가 한 번이라도 덮는 격자 칸 중심(시작 자세의 팽창 차체는 이미 점유 중이므로 제외)."""
    half = cfg.half
    reach = math.hypot(*half)
    lo = poses[:, :2].min(0) - reach
    hi = poses[:, :2].max(0) + reach
    gx = np.arange(math.floor(lo[0] / cfg.cell), math.ceil(hi[0] / cfg.cell) + 1) * cfg.cell
    gy = np.arange(math.floor(lo[1] / cfg.cell), math.ceil(hi[1] / cfg.cell) + 1) * cfg.cell
    cells = np.stack(np.meshgrid(gx, gy), -1).reshape(-1, 2)
    covered = np.zeros(len(cells), bool)
    for i in range(0, len(poses), 64):
        covered |= (rect_distance(cells, poses[i:i + 64], half) <= 0).any(0)
    covered &= rect_distance(cells, poses[:1], half)[0] > 0
    return cells[covered]


def evaluate(waypoints, snap, cfg=Config()):
    """후보 하나를 검사한다. 반환값의 verdict 는 우선순위가 가장 높은 사유, reasons 는 전부."""
    out = {'verdict': 'UNEVALUABLE', 'reasons': []}
    w = np.asarray(waypoints, float)
    if w.ndim != 2 or w.shape[1] != 3 or not len(w) or not np.isfinite(w).all():
        out['reasons'] = ['bad_input']
        return out
    if not snap.scans or not 0 <= snap.scans[-1].age <= cfg.scan_age:
        out['reasons'] = ['scan_stale']
        return out
    if snap.depth_xy is None or not 0 <= snap.depth_age <= cfg.depth_age:
        out['reasons'] = ['depth_stale']
        return out
    poses, info = interpolate(w, cfg)
    out.update(length_m=round(info['length_m'], 3), rotation_rad=round(info['rotation_rad'], 3), turn_in_place=info['turn_in_place'])
    lidar = scan_points(snap.scans[-1])
    sources = {'lidar': lidar, 'depth': np.asarray(snap.depth_xy, float).reshape(-1, 2)}
    body = (cfg.body_half_x, cfg.body_half_y)
    for name, pts in sources.items():
        if len(pts) and (rect_distance(pts, poses[:1], body)[0] < 0).any():
            out['reasons'] = [f'start_inside_body_{name}']
            return out
    reasons = []
    if info['reverse']:
        reasons.append('reverse')
    if info['jump']:
        reasons.append('jump')
    clearance = math.inf
    for name, pts in sources.items():
        if not len(pts):
            continue
        near = pts[np.hypot(pts[:, 0], pts[:, 1]) < info['length_m'] + 1.0]
        if not len(near):
            continue
        d = np.concatenate([rect_distance(near, poses[i:i + 64], cfg.half) for i in range(0, len(poses), 64)])
        d0 = d[0]
        ring = d0 <= 0                                  # 시작부터 여유 띠 안: 더 가까워질 때만 충돌
        hit = (~ring & (d.min(0) <= 0)) | (ring & (d.min(0) < d0 - cfg.start_slack))
        body_d = rect_distance(near[~ring], poses, (cfg.body_half_x, cfg.body_half_y)) if (~ring).any() else None
        if body_d is not None:
            clearance = min(clearance, float(body_d.min()))
        if hit.any():
            reasons.append(f'collision_{name}')
        out[f'start_ring_{name}'] = int(ring.sum())
    cells = swept_cells(poses, cfg)
    scans = [s for s in snap.scans if s.age <= max(cfg.free_memory, snap.scans[-1].age)]
    if cfg.free_memory <= 0:
        scans = snap.scans[-1:]
    free = seen_free(cells, scans, cfg.ray_gap) if len(cells) else np.zeros(0, bool)
    if snap.static_free is not None and len(cells):
        free |= snap.static_free(cells)
    out.update(swept_cells=int(len(cells)), unseen_cells=int((~free).sum()),
               min_clearance_m=None if clearance == math.inf else round(clearance, 3))
    if (~free).any():
        reasons.append('unobserved')
    if snap.static_occupied is not None and len(snap.static_occupied):
        pts = snap.static_occupied
        pts = pts[np.hypot(pts[:, 0], pts[:, 1]) < info['length_m'] + 1.0]
        out['static_map_conflict'] = bool(len(pts) and any(
            (rect_distance(pts, poses[i:i + 64], cfg.half) <= 0).any() for i in range(0, len(poses), 64)))
    out['reasons'] = reasons
    if 'reverse' in reasons or 'jump' in reasons:
        out['verdict'] = 'REJECT_KINEMATIC'
    elif any(r.startswith('collision') for r in reasons):
        out['verdict'] = 'REJECT_COLLISION'
    elif reasons:
        out['verdict'] = 'REJECT_UNOBSERVED'
    else:
        out['verdict'] = 'VALID'
    return out


def goal_metrics(waypoints, goal_xy):
    """끝점과 국소 목표의 관계. 목표 방향 일치: 끝점이 0.3 m 이상 움직였고 방위 차 30° 이내."""
    x, y = float(waypoints[-1][0]), float(waypoints[-1][1])
    moved = math.hypot(x, y)
    err = abs(wrap(math.atan2(y, x) - math.atan2(goal_xy[1], goal_xy[0]))) if moved >= 0.3 else None
    return {'progress_m': round(math.hypot(*goal_xy) - math.hypot(goal_xy[0] - x, goal_xy[1] - y), 3),
            'heading_err_rad': None if err is None else round(err, 3),
            'aligned': err is not None and err <= math.radians(30)}


def score(result, goal):
    """VALID 후보에만 쓰는 선택 점수(PLAN.md 에서 고정). 진행이 없으면 None."""
    if result['verdict'] != 'VALID' or goal['progress_m'] <= 0.05:
        return None
    err = goal['heading_err_rad'] if goal['heading_err_rad'] is not None else math.pi
    clear = 0.3 if result['min_clearance_m'] is None else min(result['min_clearance_m'], 0.3)
    return goal['progress_m'] - 0.3 * err + 0.5 * clear - 0.02 * result['rotation_rad']


def select(results, goals):
    """점수가 가장 높은 VALID 후보의 번호. 유효 후보가 없으면 None(아무것도 고르지 않는다)."""
    scored = [(score(r, g), i) for i, (r, g) in enumerate(zip(results, goals))]
    scored = [(s, -i) for s, i in scored if s is not None]
    return -max(scored)[1] if scored else None
