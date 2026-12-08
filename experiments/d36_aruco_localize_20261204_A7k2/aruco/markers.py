#!/usr/bin/env python3
"""아루코 표지 → 로봇 위치·방향·층 (ROS 없음, OpenCV·numpy 만).

학습 메모
  * 좌표계: base_footprint(x 앞, y 왼쪽, z 위) ← camera_link ← 광학(x 오른쪽, y 아래, z 앞).
    표지 좌표계는 x 오른쪽, y 위, z 벽에서 보는 사람 쪽(법선).
  * solvePnP IPPE_SQUARE 는 정사각형 표지에 대해 해를 두 개 낸다. 거의 정면에서 보면 두 해의 재투영 오차가 비슷해
    '어느 쪽으로 비스듬한가'를 영상만으로 정할 수 없다. 이때는 확정하지 않고 AMBIGUOUS 로 두 후보를 모두 낸다.
  * 표지 두 개 이상이 서로 떨어져 보이면 각 표지의 '위치'만 맞춰 방향을 정한다(위치는 두 해가 거의 같아 모호성이 없다).
  * 벽은 수직이라는 사실로 말이 안 되는 해(법선이 기울었거나 위아래가 뒤집힘)를 버린다.
  * 이 모듈은 '위치를 제안'할 뿐이다. 위치 확정은 로봇의 기존 AMCL 확정 기준이 한다.
"""
import json
import math
from pathlib import Path

import cv2
import numpy as np

# 표지 종류(사전). 등록부의 'family' 에 이 이름을 적는다. 적혀 있지 않은 옛 등록부는 ArUco 다.
# 같은 번호라도 종류가 다르면 다른 표지다. 'cells' 는 검은 테두리를 포함한 한 변의 칸 수(인쇄 크기 정수배용).
# 'refine': 꼭짓점 다듬기. AprilTag 는 OpenCV 에 들어 있는 AprilTag 방식 검출을 'apriltag' 로 고를 수 있다(비교 시험 대상).
FAMILIES = {'aruco_4x4_50': {'dict': cv2.aruco.DICT_4X4_50, 'cells': 6, 'refine': 'subpix', 'label': 'ArUco 4x4'},
            'apriltag_36h11': {'dict': cv2.aruco.DICT_APRILTAG_36h11, 'cells': 8, 'refine': 'subpix', 'label': 'AprilTag 36h11'}}
DEFAULT_FAMILY = 'aruco_4x4_50'
DICT_ID = FAMILIES[DEFAULT_FAMILY]['dict']
REFINE = {'subpix': cv2.aruco.CORNER_REFINE_SUBPIX, 'apriltag': cv2.aruco.CORNER_REFINE_APRILTAG, 'none': cv2.aruco.CORNER_REFINE_NONE}


def family_of(reg):
    f = reg.get('family', DEFAULT_FAMILY)
    if f not in FAMILIES:
        raise ValueError(f'모르는 표지 종류: {f}')
    return f

# D28 light_mapping.launch.py 의 기본 장착값. camera_y 와 컬러 렌즈의 좌우 어긋남은 실측 전이라 0 으로 둔다.
MOUNT = {'base_footprint_z': 0.16, 'camera_x': 0.084, 'camera_y': 0.0, 'camera_z': 0.032,
         'roll': 0.002, 'pitch': 0.044, 'yaw': 0.0}
MIN_SIDE_PX, MAX_RANGE_M = 24.0, 3.0          # 이보다 작거나 먼 표지는 자세 오차가 커서 쓰지 않는다
MAX_NORMAL_TILT, MIN_UP_Z = 0.35, 0.90
AMBIG_ERR_RATIO, AMBIG_YAW = 2.0, math.radians(8)
MIN_FRAMES, MAX_SPREAD_XY, MAX_SPREAD_YAW, MAX_AMBIG_FRACTION = 5, 0.15, math.radians(5), 0.2
MULTI_MIN_SEPARATION, MULTI_MAX_RESIDUAL = 0.5, 0.15


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def circular_mean(angles):
    return math.atan2(sum(map(math.sin, angles)), sum(map(math.cos, angles)))


def rpy(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def base_from_optical(mount=MOUNT):
    """광학 좌표의 점 p 를 base_footprint 로: R @ p + t."""
    optical = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])    # camera_link ← 광학
    R = rpy(mount['roll'], mount['pitch'], mount['yaw']) @ optical
    t = np.array([mount['camera_x'], mount['camera_y'], mount['base_footprint_z'] + mount['camera_z']])
    return R, t


class Camera:
    def __init__(self, K, dist, width, height, note=''):
        self.K = np.asarray(K, np.float64).reshape(3, 3)
        self.dist = np.asarray(dist, np.float64).ravel()
        self.width, self.height, self.note = int(width), int(height), note

    @classmethod
    def load(cls, path):
        d = json.loads(Path(path).read_text())
        return cls(d['K'], d['dist'], d['width'], d['height'], d.get('note', ''))

    def save(self, path, **extra):
        with open(path, 'x') as f:
            json.dump(dict(width=self.width, height=self.height, K=self.K.tolist(), dist=self.dist.tolist(), note=self.note, **extra), f, indent=1)


def detect(gray, family=DEFAULT_FAMILY, refine=None):
    """{번호: 네 꼭짓점(좌상·우상·우하·좌하) 화소}. 같은 번호가 두 번 보이면 그 번호는 버린다. 한 번에 한 종류만 찾는다."""
    spec = FAMILIES[family]
    d = cv2.aruco.Dictionary_get(spec['dict'])
    p = cv2.aruco.DetectorParameters_create()
    p.cornerRefinementMethod = REFINE[refine or spec['refine']]
    corners, ids, _ = cv2.aruco.detectMarkers(gray, d, parameters=p)
    if ids is None:
        return {}
    seen, out = {}, {}
    for c, i in zip(corners, ids.flatten()):
        seen[int(i)] = seen.get(int(i), 0) + 1
        out[int(i)] = c.reshape(4, 2).astype(np.float64)
    return {i: c for i, c in out.items() if seen[i] == 1}


def marker_in_base(corners, camera, size, mount=MOUNT):
    """한 표지의 가능한 자세들(base_footprint 기준), 재투영 오차가 작은 순서. 말이 안 되는 해는 뺀다."""
    side = float(np.mean([np.linalg.norm(corners[i] - corners[(i + 1) % 4]) for i in range(4)]))
    if side < MIN_SIDE_PX:
        return []
    h = size / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float64)
    n, rvecs, tvecs, errs = cv2.solvePnPGeneric(obj, corners.reshape(4, 1, 2), camera.K, camera.dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    R_bo, t_bo = base_from_optical(mount)
    out = []
    for k in range(n):
        R_om, _ = cv2.Rodrigues(rvecs[k])
        t = tvecs[k].ravel()
        if t[2] <= 0 or np.linalg.norm(t) > MAX_RANGE_M:
            continue
        p = R_bo @ t + t_bo
        normal, up = R_bo @ R_om[:, 2], R_bo @ R_om[:, 1]
        if abs(normal[2]) > MAX_NORMAL_TILT or up[2] < MIN_UP_Z or float(normal @ (t_bo - p)) <= 0:
            continue
        proj, _ = cv2.projectPoints(obj, rvecs[k], tvecs[k], camera.K, camera.dist)
        err = float(np.sqrt(np.mean(np.sum((proj.reshape(4, 2) - corners) ** 2, 1))))
        out.append({'p': p, 'normal': normal, 'phi': math.atan2(normal[1], normal[0]), 'err': err, 'side_px': side})
    return sorted(out, key=lambda s: s['err'])


def robot_from_marker(sol, marker):
    """표지의 지도 자세(x, y, normal_yaw)와 base 기준 관측으로 로봇의 지도 자세."""
    yaw = wrap(marker['normal_yaw'] - sol['phi'])
    c, s = math.cos(yaw), math.sin(yaw)
    return (marker['x'] - (c * sol['p'][0] - s * sol['p'][1]), marker['y'] - (s * sol['p'][0] + c * sol['p'][1]), yaw)


def marker_from_robot(sol, robot):
    """반대 방향(현장 등록): 로봇의 지도 자세 + 관측 → 표지의 지도 자세."""
    x, y, yaw = robot
    c, s = math.cos(yaw), math.sin(yaw)
    return {'x': x + c * sol['p'][0] - s * sol['p'][1], 'y': y + s * sol['p'][0] + c * sol['p'][1],
            'z': float(sol['p'][2]), 'normal_yaw': wrap(yaw + sol['phi'])}


def fit_2d(base_pts, map_pts):
    """map = R(yaw) base + t 의 최소제곱 해. 반환 (x, y, yaw, 최대 잔차)."""
    b, m = np.asarray(base_pts, float), np.asarray(map_pts, float)
    bc, mc = b - b.mean(0), m - m.mean(0)
    yaw = math.atan2(float(np.sum(bc[:, 0] * mc[:, 1] - bc[:, 1] * mc[:, 0])), float(np.sum(bc * mc)))
    R = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    t = m.mean(0) - R @ b.mean(0)
    return float(t[0]), float(t[1]), yaw, float(np.max(np.linalg.norm(b @ R.T + t - m, axis=1)))


def load_registries(path):
    """등록부 파일 하나 또는 폴더. 같은 종류의 같은 번호가 두 등록부에 겹치면 거부한다."""
    path = Path(path)
    files = sorted(path.glob('*.json')) if path.is_dir() else [path]
    regs, owner = [], {}
    for f in files:
        r = json.loads(f.read_text())
        family = family_of(r)
        for i in r['markers']:
            if (family, i) in owner:
                raise ValueError(f'표지 {family} #{i} 가 {owner[family, i]} 와 {f.name} 두 곳에 있다')
            owner[family, i] = f.name
        regs.append(r)
    return regs


def choose_registry(regs, seen_ids):
    """본 번호로 건물·층(등록부)을 정한다. 서로 다른 층의 표지가 섞이면 정하지 않는다."""
    hit = [r for r in regs if any(str(i) in r['markers'] for i in seen_ids)]
    if len(hit) > 1:
        raise ValueError('서로 다른 층의 표지가 함께 보인다: ' + ', '.join(f"{r['building']} {r['floor']}" for r in hit))
    return hit[0] if hit else None


def frame_pose(found, reg, camera, mount=MOUNT):
    """한 장의 검출 → {'method', 'poses': [(x,y,yaw)…](2개면 모호), 'ids', 'range'} 또는 None."""
    obs = []
    for i, corners in found.items():
        m = reg['markers'].get(str(i))
        if m is None:
            continue
        sols = marker_in_base(corners, camera, reg['marker_size_m'], mount)
        if sols:
            obs.append((i, m, sols))
    if not obs:
        return None
    if len(obs) >= 2:
        pts = np.array([[m['x'], m['y']] for _, m, _ in obs])
        if max(np.linalg.norm(a - b) for a in pts for b in pts) >= MULTI_MIN_SEPARATION:
            x, y, yaw, residual = fit_2d([s[0]['p'][:2] for _, _, s in obs], pts)
            if residual <= MULTI_MAX_RESIDUAL:
                return {'method': 'multi', 'poses': [(x, y, yaw)], 'ids': sorted(i for i, _, _ in obs),
                        'range': float(min(np.linalg.norm(s[0]['p'][:2]) for _, _, s in obs))}
            return None                      # 등록 위치와 서로 어긋난다: 표지를 옮겼거나 등록이 틀렸다
    i, m, sols = max(obs, key=lambda o: o[2][0]['side_px'])
    poses = [robot_from_marker(sols[0], m)]
    if len(sols) > 1 and sols[1]['err'] < max(sols[0]['err'], 0.05) * AMBIG_ERR_RATIO:
        other = robot_from_marker(sols[1], m)
        if abs(wrap(other[2] - poses[0][2])) > AMBIG_YAW:
            poses.append(other)
    return {'method': 'single', 'poses': poses, 'ids': [i], 'range': float(np.linalg.norm(sols[0]['p'][:2]))}


def summarize(poses):
    xy = np.array([p[:2] for p in poses])
    x, y = np.median(xy, axis=0)
    yaw = circular_mean([p[2] for p in poses])
    return {'x': round(float(x), 3), 'y': round(float(y), 3), 'yaw': round(yaw, 4),
            'spread_xy': round(float(np.percentile(np.hypot(*(xy - [x, y]).T), 90)), 3),
            'spread_yaw': round(float(np.percentile([abs(wrap(p[2] - yaw)) for p in poses], 90)), 4)}


def estimate(detections, regs, camera, mount=MOUNT, family=DEFAULT_FAMILY):
    """detections: 정지 상태에서 찍은 여러 장의 detect(…, family) 결과. 같은 종류의 등록부만 쓴다.
    상태: OK | AMBIGUOUS | UNSTABLE | TOO_FEW | NONE | UNREGISTERED."""
    regs = [r for r in regs if family_of(r) == family]
    seen = sorted({i for d in detections for i in d})
    base = {'frames': len(detections), 'seen_ids': seen, 'family': family}
    if not seen:
        return dict(base, status='NONE')
    reg = choose_registry(regs, seen)
    if reg is None:
        return dict(base, status='UNREGISTERED')
    base.update({k: reg.get(k) for k in ('building', 'floor', 'floor_id', 'map_version_id')})
    per = [f for f in (frame_pose(d, reg, camera, mount) for d in detections) if f]
    multi = [f for f in per if f['method'] == 'multi']
    use = multi if len(multi) >= MIN_FRAMES else per
    if len(use) < MIN_FRAMES:
        return dict(base, status='TOO_FEW', used=len(use))
    ids = sorted({i for f in use for i in f['ids']})
    base.update(used=len(use), ids=ids, method='multi' if use is multi else 'single',
                range_m=round(float(np.median([f['range'] for f in use])), 2))
    ambiguous = [f for f in use if len(f['poses']) > 1]
    if len(ambiguous) > MAX_AMBIG_FRACTION * len(use):
        # 두 해는 장면마다 오차 순서가 바뀔 수 있다 → 방향으로 두 무리를 나눈다
        everything = [p for f in ambiguous for p in f['poses']]
        pivot = circular_mean([p[2] for p in everything])
        groups = [[p for p in everything if wrap(p[2] - pivot) < 0], [p for p in everything if wrap(p[2] - pivot) >= 0]]
        return dict(base, status='AMBIGUOUS', candidates=[summarize(g) for g in groups if g])
    pose = summarize([f['poses'][0] for f in use if len(f['poses']) == 1])
    stable = pose['spread_xy'] <= MAX_SPREAD_XY and pose['spread_yaw'] <= MAX_SPREAD_YAW
    return dict(base, status='OK' if stable else 'UNSTABLE', pose=pose)


# ---------------------------------------------------------------- 지도 위 등록
def load_map(yaml_path):
    """map_server 의 trinary 지도 → (점유 bool, 자유 bool, 해상도, 원점). 행 0 이 원점의 y."""
    import yaml
    meta = yaml.safe_load(Path(yaml_path).read_text())
    img = cv2.imread(str(Path(yaml_path).parent / meta['image']), cv2.IMREAD_UNCHANGED)
    if img is None or img.ndim != 2:
        raise ValueError('지도 그림을 읽지 못했다')
    p = (255.0 - img.astype(float)) / 255.0 if not meta.get('negate') else img.astype(float) / 255.0
    return np.flipud(p > meta['occupied_thresh']), np.flipud(p < meta['free_thresh']), float(meta['resolution']), meta['origin']


def snap_to_wall(grid, x, y, search=0.5, fit=0.6):
    """사람이 짚은 (x, y) 근처의 벽 면과 법선(자유 공간 쪽). 곧은 벽이 아니면 거부한다."""
    occ, free, res, origin = grid
    rows, cols = np.nonzero(occ)
    px, py = origin[0] + (cols + 0.5) * res, origin[1] + (rows + 0.5) * res
    d = np.hypot(px - x, py - y)
    if d.size == 0 or d.min() > search:
        raise ValueError(f'{search} m 안에 벽이 없다')
    k = int(d.argmin())
    near = np.hypot(px - px[k], py - py[k]) <= fit
    pts = np.column_stack([px[near], py[near]])
    if len(pts) < 6:
        raise ValueError('벽 칸이 너무 적다')
    mean = pts.mean(0)
    values, vectors = np.linalg.eigh(np.cov((pts - mean).T))
    straight = float(values[0] / max(values[1], 1e-12))
    if straight > 0.12:
        raise ValueError(f'이 근처는 곧은 벽이 아니다(모서리·잡음, 비율 {straight:.2f}). 평평한 벽 가운데를 고른다')
    along, normal = vectors[:, 1], vectors[:, 0]

    def free_count(sign):
        n = 0
        for a in np.linspace(-0.3, 0.3, 13):
            for b in (0.15, 0.25, 0.35):
                q = mean + along * a + normal * sign * b
                c, r = int((q[0] - origin[0]) // res), int((q[1] - origin[1]) // res)
                n += 0 <= r < free.shape[0] and 0 <= c < free.shape[1] and bool(free[r, c])
        return n

    plus, minus = free_count(1), free_count(-1)
    if max(plus, minus) < 12 or abs(plus - minus) < 8:
        raise ValueError('벽의 어느 쪽이 통로인지 정할 수 없다')
    if minus > plus:
        normal = -normal
    q = np.array([x, y])
    foot = mean + along * float((q - mean) @ along) + normal * (res / 2)      # 점유 칸 중심선 → 통로 쪽 면
    return {'x': round(float(foot[0]), 3), 'y': round(float(foot[1]), 3),
            'normal_yaw': round(math.atan2(normal[1], normal[0]), 4), 'straightness': round(straight, 3)}
