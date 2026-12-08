#!/usr/bin/env python3
"""TF 보정 후보가 Depth 장애물 필터에 미치는 영향(합성 장면 + 배포본 필터 코드, 하드웨어 없음).

역할: 실제 카메라 자세(높이 H, 아래 기울기 θ)가 만드는 점군을 합성하고, 후보별 TF 로 배포본 `filtering.filter_points` 를
  그대로 실행해 ① 빈 바닥이 장애물로 표시되는 점 수와 가장 가까운 거리 ② 낮은 상자(높이 5·10·20 cm)의 검출 여부를 센다.
필요성: LiDAR 문제를 고치는 TF 변경(base_footprint_z)은 Depth 높이도 함께 바꾼다. 치명 셀 수만 보면 바닥 오검출을 놓친다.
알고리즘: 640x400 깊이 화소마다 광선-바닥/상자 교차 → 광학 프레임 점(x 우, y 하, z 전방) → 거리 잡음 σ=0.0025·d² →
  필터(1차원 stride 4, 거리 0.20~2.50 m, 높이 0.025~0.35 m, self_radius 0.19 m: 로봇 설치본 설정).
좌표·단위: base_footprint(x 전방, y 좌, z 상), m, rad. pitch(+)=아래로 숙임. 카메라 x=0.084 m.
한계: FOV(수평 67.9°, 수직 45.3°)는 공칭값 가정, 잡음·반사·점군 결손·롤·스케일 편향은 단순화/무시. 실측을 대신하지 않는다.
사용: depth_tf_candidates.py <배포 filtering.py 가 있는 폴더> <출력 json>"""
import json, math, sys
from types import SimpleNamespace
import numpy as np
sys.path.insert(0, sys.argv[1]); from filtering import filter_points  # noqa: E402

W, H_PIX, HFOV, VFOV = 640, 400, math.radians(67.9), math.radians(45.3)
FX, FY = (W / 2) / math.tan(HFOV / 2), (H_PIX / 2) / math.tan(VFOV / 2)
CAM_X = 0.084
u, v = np.meshgrid(np.arange(W) + 0.5, np.arange(H_PIX) + 0.5)
DIR_OPT = np.stack([(u - W / 2) / FX, (v - H_PIX / 2) / FY, np.ones_like(u)], axis=-1).reshape(-1, 3)   # 광학 z=1 평면
R_LINK_OPT = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)                                        # optical -> camera_link


def ry(p):                                                                  # +p = 아래로 숙임
    return np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])


def scene(h, pitch, boxes, seed=0):
    """실제 카메라에서 본 점(광학 프레임)과 각 점의 정체(0 바닥, k 상자 k)."""
    R = ry(pitch) @ R_LINK_OPT; o = np.array([CAM_X, 0.0, h]); d = DIR_OPT @ R.T
    t = np.full(len(d), np.inf); label = np.zeros(len(d), int)
    down = d[:, 2] < -1e-9; t[down] = -o[2] / d[down, 2]
    for k, (x, y, w, height, depth) in enumerate(boxes, 1):
        lo = np.array([x, y - w / 2, 0.0]); hi = np.array([x + depth, y + w / 2, height])
        with np.errstate(divide='ignore', invalid='ignore'):
            t1, t2 = (lo - o) / d, (hi - o) / d
        tn = np.nanmax(np.minimum(t1, t2), axis=1); tf = np.nanmin(np.maximum(t1, t2), axis=1)
        hit = (tn <= tf) & (tn > 0) & (tn < t); t[hit] = tn[hit]; label[hit] = k
    pts = DIR_OPT * np.where(np.isfinite(t) & (t <= 4.0), t, np.nan)[:, None]   # t 는 광학 z 거리(방향의 z=1). 4 m 밖은 무효
    rng = np.random.default_rng(seed); z = np.nan_to_num(pts[:, 2])             # (v1 은 지평선 근처 원거리 광선의 잡음이 폭주해
    pts = pts * (1 + rng.normal(0, 0.0025 * z))[:, None]                        #  가까운 가짜 점을 만들었다 → v1 보존, 수정)
    return pts, label


def tf_for(bz, cz, pitch):
    R = ry(pitch) @ R_LINK_OPT
    q = quat(R)
    return SimpleNamespace(translation=SimpleNamespace(x=CAM_X, y=0.0, z=bz + cz), rotation=SimpleNamespace(x=q[0], y=q[1], z=q[2], w=q[3]))


def quat(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return x, y, z, w


def run(h, th, bz, cz, tp, minh=0.025):
    t = tf_for(bz, cz, tp)
    pts, label = scene(h, th, [])
    P = pts[::4]; L = label[::4]
    marked, clear, _ = filter_points(P, t, 0.20, 2.50, minh, 0.35, 0.19)
    Rm = ry(tp) @ R_LINK_OPT
    body = marked @ Rm.T + np.array([CAM_X, 0, bz + cz])
    res = {'floor_marked_points': int(len(marked)), 'floor_nearest_m': None if not len(body) else round(float(body[:, 0].min()), 2)}
    boxes = {}
    for height in (0.05, 0.10, 0.20):
        for dist in (0.5, 1.0, 1.5, 2.0):
            pts, label = scene(h, th, [(dist, 0.0, 0.20, height, 0.10)])
            P, L = pts[::4], label[::4]
            fin = np.isfinite(P).all(axis=1)
            P, L = P[fin], L[fin]
            body = P @ Rm.T + np.array([CAM_X, 0, bz + cz]); rngd = np.linalg.norm(P, axis=1)
            sel = (L == 1) & (rngd >= 0.20) & (rngd <= 2.50) & (body[:, 2] >= minh) & (body[:, 2] <= 0.35) & (np.hypot(body[:, 0], body[:, 1]) > 0.19)
            boxes[f'{int(height * 100)}cm@{dist}m'] = {'visible_points': int((L == 1).sum()), 'marked_points': int(sel.sum())}
    res['boxes'] = boxes
    return res


VARIANTS = {   # 이름: (base_footprint_z, camera_z, camera_pitch)  — base_link 기준 camera_z
    'deployed': (0.0, 0.03, 0.0),
    'C1_overnight(bz.145,cz.03,p0)': (0.145, 0.03, 0.0),
    'z019_only(bz0,cz.19,p0)': (0.0, 0.19, 0.0),
    'bz0,cz.192,p.104': (0.0, 0.192, 0.104),
    'bz.145,cz.047,p.104': (0.145, 0.047, 0.104),
}
OUT = {'assumed_true_pose': {}, 'sensitivity_bz.145,cz.047,p.104': {}}
for name, (h, th) in {'true H0.19 pitch6deg(11/13 estimate)': (0.19, 0.104), 'true H0.19 pitch0': (0.19, 0.0)}.items():
    OUT['assumed_true_pose'][name] = {k: run(h, th, *vals) for k, vals in VARIANTS.items()}
for dp in (-2, -1, 0, 1, 2):
    for dh in (-0.01, 0.0, 0.01):
        r = run(0.19 + dh, 0.104 + math.radians(dp), 0.145, 0.047, 0.104)
        OUT['sensitivity_bz.145,cz.047,p.104'][f'true pitch {dp:+d}deg, height {dh * 100:+.0f}cm'] = {'floor_marked_points': r['floor_marked_points'], 'floor_nearest_m': r['floor_nearest_m']}
for dp in (0, 1, 2):
    r = run(0.19, 0.104 + math.radians(dp), 0.145, 0.047, 0.104, minh=0.05)
    OUT.setdefault('min_height_0.05_calibrated', {})[f'true pitch {dp:+d}deg'] = {'floor_marked_points': r['floor_marked_points'], 'floor_nearest_m': r['floor_nearest_m'], 'boxes_5cm_10cm': {k: v for k, v in r['boxes'].items() if k.startswith(('5cm', '10cm'))}}
# 부호·규약 점검: 배포 TF 로 본 바닥 평면이 11/13 실측 적합(z=0.1045x-0.171)과 같은 형태인지
pts, _ = scene(0.19, 0.104, []); P = pts[::4]; P = P[np.isfinite(P).all(axis=1) & (np.linalg.norm(P, axis=1) < 2.5)]
body = P @ (ry(0.0) @ R_LINK_OPT).T + np.array([CAM_X, 0, 0.03])
A = np.c_[body[:, 0], body[:, 1], np.ones(len(body))]; c = np.linalg.lstsq(A, body[:, 2], rcond=None)[0]
OUT['convention_check_deployed_floor_fit'] = {'synthetic z=a*x+b*y+c': [round(float(a), 4) for a in c], 'measured_1113': [0.1045, -0.0073, -0.1712]}
open(sys.argv[2], 'w').write(json.dumps(OUT, indent=1))
print(json.dumps(OUT['convention_check_deployed_floor_fit']))
for pose, d in OUT['assumed_true_pose'].items():
    print('==', pose)
    for k, r in d.items():
        det = ' '.join(f"{n}:{b['marked_points']}/{b['visible_points']}" for n, b in r['boxes'].items())
        print(f"  {k:32s} floor={r['floor_marked_points']:5d} nearest={r['floor_nearest_m']}  {det}")
print('== sensitivity')
for k, v in OUT['sensitivity_bz.145,cz.047,p.104'].items():
    print(' ', k, v)
