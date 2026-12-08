"""RGB-D visual odometry 시제품(OpenCV, ROS 없음). 연구용 — TF·토픽을 내지 않고 어떤 제어에도 연결하지 않는다.

방식: 기준 영상의 깊이 있는 특징점(3D) ↔ 현재 영상의 화소(2D) → PnP RANSAC. 추적은 LK 광류(작은 움직임) 또는 ORB 정합(큰 움직임).
출력: 기준 몸체 좌표에서 본 현재 몸체의 자세(6자유도)와 평면(x, y, yaw) 3자유도 재적합, 품질값.
**lost 는 '정지'가 아니다.** lost 면 움직임 값을 내지 않는다(None).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class Params:
    method: str = 'lk'                 # 'lk' | 'orb'
    max_features: int = 600
    quality: float = 0.01
    min_distance: int = 7
    z_min: float = 0.25
    z_max: float = 3.0
    fb_max_px: float = 1.0             # LK 앞뒤 추적 차
    ratio: float = 0.8                 # ORB 비율 시험
    ransac_px: float = 2.0
    ransac_iters: int = 200
    # lost 판정(시험 전에 정한 후보값)
    min_inliers: int = 25
    min_inlier_ratio: float = 0.5
    max_rmse_px: float = 1.2
    min_grid_cells: int = 3            # 4×3 격자에서 inlier가 있는 칸
    max_trans_m: float = 0.5           # 기준 영상과의 이동이 이보다 크면 믿지 않는다
    max_rot_deg: float = 45.0
    depth_mask: bool = True            # 깊이가 있는 화소에서 특징을 찾는다(False: 영상 전체에서 찾고 깊이 있는 것만 남김)
    rot_px: float = 1.5                # 회전 전용 추정의 inlier 한도
    rot_min_inliers: int = 40
    rot_min_inlier_ratio: float = 0.6
    rot_min_cells: int = 4


class Frame:
    """영상 한 장의 특징. depth: m, 측정 없음 NaN (색상 화소에 정합돼 있어야 한다)."""

    def __init__(self, gray, depth, K, p: Params):
        self.gray = gray
        self.K = K
        mask = None
        if p.depth_mask and depth is not None:
            mask = cv2.erode(np.isfinite(depth).astype(np.uint8) * 255, np.ones((3, 3), np.uint8))
        # 회전 전용 추정에 쓰는 영상 전체의 특징(깊이 불필요)
        c = cv2.goodFeaturesToTrack(gray, 400, 0.01, 10)
        self.rot_uv = np.zeros((0, 2), np.float32) if c is None else c.reshape(-1, 2)
        if p.method == 'orb':
            orb = cv2.ORB_create(nfeatures=p.max_features, fastThreshold=7)
            kp, des = orb.detectAndCompute(gray, None)
            self.all_uv, self.all_des = np.array([k.pt for k in kp], np.float32).reshape(-1, 2), des     # 정합 대상은 전체
            if mask is not None:
                kp, des = orb.detectAndCompute(gray, mask)
            uv = np.array([k.pt for k in kp], np.float32).reshape(-1, 2)
        else:
            c = cv2.goodFeaturesToTrack(gray, p.max_features * 2, p.quality, p.min_distance, mask=mask)
            uv = np.zeros((0, 2), np.float32) if c is None else c.reshape(-1, 2)
            des = None
        self.n_detected = len(uv)
        pts3, keep = [], []
        if depth is not None:
            h, w = depth.shape
            for i, (u, v) in enumerate(uv):
                ui, vi = int(round(float(u))), int(round(float(v)))
                if not (1 <= ui < w - 1 and 1 <= vi < h - 1):
                    continue
                win = depth[vi - 1:vi + 2, ui - 1:ui + 2]
                good = win[np.isfinite(win)]
                if len(good) < 5 or np.ptp(good) > 0.05 * np.median(good):    # 깊이 구멍·경계
                    continue
                z = float(np.median(good))
                if not p.z_min <= z <= p.z_max:
                    continue
                pts3.append(((u - K[0, 2]) / K[0, 0] * z, (v - K[1, 2]) / K[1, 1] * z, z))
                keep.append(i)
        keep = keep[:p.max_features]
        self.uv = uv[keep]
        self.xyz = np.array(pts3[:p.max_features], np.float64).reshape(-1, 3)
        self.des = None if des is None else des[keep]
        self.n_with_depth = len(self.uv)


def _match(ref: Frame, cur: Frame, p: Params):
    """(기준 3D, 현재 2D)."""
    if p.method == 'orb':
        if ref.des is None or cur.all_des is None or len(ref.uv) < 4 or len(cur.all_uv) < 4:
            return np.zeros((0, 3)), np.zeros((0, 2))
        m = cv2.BFMatcher(cv2.NORM_HAMMING).knnMatch(ref.des, cur.all_des, k=2)
        good = [a[0] for a in m if len(a) == 2 and a[0].distance < p.ratio * a[1].distance]
        return ref.xyz[[g.queryIdx for g in good]], cur.all_uv[[g.trainIdx for g in good]].astype(float)
    if len(ref.uv) < 4:
        return np.zeros((0, 3)), np.zeros((0, 2))
    lk = dict(winSize=(21, 21), maxLevel=4, criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))
    p0 = ref.uv.reshape(-1, 1, 2)
    p1, s1, _ = cv2.calcOpticalFlowPyrLK(ref.gray, cur.gray, p0, None, **lk)
    back, s2, _ = cv2.calcOpticalFlowPyrLK(cur.gray, ref.gray, p1, None, **lk)
    fb = np.linalg.norm((back - p0).reshape(-1, 2), axis=1)
    h, w = cur.gray.shape
    q = p1.reshape(-1, 2)
    ok = (s1.ravel() == 1) & (s2.ravel() == 1) & (fb < p.fb_max_px) & (q[:, 0] >= 0) & (q[:, 0] < w) & (q[:, 1] >= 0) & (q[:, 1] < h)
    return ref.xyz[ok], q[ok].astype(float)


def _se3(rvec, tvec):
    T = np.eye(4)
    T[:3, :3] = cv2.Rodrigues(np.asarray(rvec, float))[0]
    T[:3, 3] = np.asarray(tvec, float).ravel()
    return T


def base_pose(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    T = np.eye(4)
    T[:2, :2] = [[c, -s], [s, c]]
    T[:2, 3] = [x, y]
    return T


def refine_planar(xyz, uv, K, T_bc, start, iters=15):
    """바닥 평면 위 이동(x, y, yaw)만으로 재투영 오차를 줄인다(Huber 가중 Gauss-Newton). 반환 (x,y,yaw), rmse, 정보행렬."""
    T_cb = np.linalg.inv(T_bc)
    Xb = xyz @ T_bc[:3, :3].T + T_bc[:3, 3]

    def residual(s):
        M = T_cb @ np.linalg.inv(base_pose(*s))              # 기준 몸체 → 현재 카메라
        q = Xb @ M[:3, :3].T + M[:3, 3]
        z = np.maximum(q[:, 2], 1e-3)
        return (np.stack((K[0, 0] * q[:, 0] / z + K[0, 2], K[1, 1] * q[:, 1] / z + K[1, 2]), 1) - uv).ravel()

    s = np.array(start, float)
    H = np.eye(3)
    for _ in range(iters):
        r = residual(s)
        J = np.stack([(residual(s + d) - r) / 1e-6 for d in np.eye(3) * 1e-6], 1)
        e = np.repeat(np.linalg.norm(r.reshape(-1, 2), axis=1), 2)
        w = np.minimum(1.0, 1.0 / np.maximum(e, 1e-9))
        H = J.T @ (J * w[:, None])
        step = np.linalg.solve(H + 1e-9 * np.eye(3), -J.T @ (w * r))
        s += step
        if np.linalg.norm(step) < 1e-7:
            break
    r = residual(s)
    return s, float(np.sqrt(np.mean(np.sum(r.reshape(-1, 2) ** 2, axis=1)))), H


def estimate(ref: Frame, cur: Frame, T_bc, p: Params):
    """ref → cur 몸체 이동. T_bc: 카메라 광학 → base(4×4)."""
    out = {'lost': True, 'reason': 'FEW_DEPTH_FEATURES', 'detected': ref.n_detected, 'with_depth': ref.n_with_depth,
           'matches': 0, 'inliers': 0, 'inlier_ratio': 0.0, 'rmse_px': None, 'grid_cells': 0, 'motion6': None, 'planar': None}
    if ref.n_with_depth < p.min_inliers:
        return out
    X, uv = _match(ref, cur, p)
    out['matches'] = len(X)
    if len(X) < p.min_inliers:
        out['reason'] = 'FEW_MATCHES'
        return out
    cv2.setRNGSeed(0)
    ok, rv, tv, inl = cv2.solvePnPRansac(X, uv, ref.K, None, reprojectionError=p.ransac_px, iterationsCount=p.ransac_iters,
                                         confidence=0.999, flags=cv2.SOLVEPNP_AP3P)
    if not ok or inl is None or len(inl) < 4:
        out['reason'] = 'PNP_FAILED'
        return out
    inl = inl.ravel()
    rv, tv = cv2.solvePnPRefineLM(X[inl], uv[inl], ref.K, None, rv, tv)
    proj = cv2.projectPoints(X[inl], rv, tv, ref.K, None)[0].reshape(-1, 2)
    rmse = float(np.sqrt(np.mean(np.sum((proj - uv[inl]) ** 2, axis=1))))
    h, w = cur.gray.shape
    cells = {(int(u * 4 / w), int(v * 3 / h)) for u, v in uv[inl]}
    T_cur_ref = _se3(rv, tv)                                     # 기준 카메라 좌표 → 현재 카메라 좌표
    motion = T_bc @ np.linalg.inv(T_cur_ref) @ np.linalg.inv(T_bc)    # 기준 몸체에서 본 현재 몸체
    trans = float(np.linalg.norm(motion[:3, 3]))
    rot = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(motion[:3, :3]) - 1) / 2))))
    out.update(inliers=int(len(inl)), inlier_ratio=round(len(inl) / len(X), 3), rmse_px=round(rmse, 3), grid_cells=len(cells))
    for bad, why in ((len(inl) < p.min_inliers, 'FEW_INLIERS'), (len(inl) / len(X) < p.min_inlier_ratio, 'LOW_INLIER_RATIO'),
                     (rmse > p.max_rmse_px, 'HIGH_REPROJECTION'), (len(cells) < p.min_grid_cells, 'POOR_COVERAGE'),
                     (trans > p.max_trans_m or rot > p.max_rot_deg, 'IMPLAUSIBLE_MOTION')):
        if bad:
            out['reason'] = why
            return out
    yaw = math.atan2(motion[1, 0], motion[0, 0])
    s, rmse2, H = refine_planar(X[inl], uv[inl], ref.K, T_bc, (motion[0, 3], motion[1, 3], yaw))
    cov = np.linalg.pinv(H) * max(rmse2 ** 2 / 2, 0.01)          # 대략의 값(화소 오차가 독립이라는 가정 — 낙관적)
    out.update(lost=False, reason='OK',
               motion6={'x': float(motion[0, 3]), 'y': float(motion[1, 3]), 'z': float(motion[2, 3]), 'yaw': yaw, 'rot_deg': rot},
               planar={'x': float(s[0]), 'y': float(s[1]), 'yaw': float(s[2]), 'rmse_px': round(rmse2, 3),
                       'std': [float(math.sqrt(max(cov[i, i], 0.0))) for i in range(3)]})
    return out


def _kabsch(a, b):
    """b ≈ R·a 인 회전."""
    u, _, vt = np.linalg.svd(b.T @ a)
    d = np.sign(np.linalg.det(u @ vt))
    return u @ np.diag([1.0, 1.0, d]) @ vt


def estimate_rotation(ref: Frame, cur: Frame, T_bc, p: Params, iters=150, seed=0):
    """깊이를 쓰지 않는 회전 추정(방향 벡터 정합 RANSAC). 이동이 있으면 가까운 특징에서 오차가 생긴다 — 제자리 회전 확인용.

    lost 면 yaw 는 None 이다(회전 0 이 아니다)."""
    out = {'lost': True, 'reason': 'FEW_FEATURES', 'matches': 0, 'inliers': 0, 'inlier_ratio': 0.0, 'yaw': None, 'rot_deg': None}
    if len(ref.rot_uv) < p.rot_min_inliers:
        return out
    lk = dict(winSize=(21, 21), maxLevel=5, criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))
    p0 = ref.rot_uv.reshape(-1, 1, 2)
    p1, s1, _ = cv2.calcOpticalFlowPyrLK(ref.gray, cur.gray, p0, None, **lk)
    back, s2, _ = cv2.calcOpticalFlowPyrLK(cur.gray, ref.gray, p1, None, **lk)
    ok = (s1.ravel() == 1) & (s2.ravel() == 1) & (np.linalg.norm((back - p0).reshape(-1, 2), axis=1) < p.fb_max_px)
    a2, b2 = p0.reshape(-1, 2)[ok].astype(float), p1.reshape(-1, 2)[ok].astype(float)
    h, w = cur.gray.shape
    inview = (b2[:, 0] >= 0) & (b2[:, 0] < w) & (b2[:, 1] >= 0) & (b2[:, 1] < h)
    a2, b2 = a2[inview], b2[inview]
    out['matches'] = len(a2)
    if len(a2) < p.rot_min_inliers:
        out['reason'] = 'FEW_MATCHES'
        return out
    Ki = np.linalg.inv(ref.K)
    unit = lambda q: (lambda v: v / np.linalg.norm(v, axis=1)[:, None])(np.c_[q, np.ones(len(q))] @ Ki.T)
    a, b = unit(a2), unit(b2)
    rng = np.random.default_rng(seed)

    def err(R):
        q = a @ R.T @ ref.K.T
        return np.linalg.norm(q[:, :2] / q[:, 2:3] - b2, axis=1)

    best = None
    for _ in range(iters):
        i = rng.choice(len(a), 2, replace=False)
        inl = err(_kabsch(a[i], b[i])) < p.rot_px
        if best is None or inl.sum() > best.sum():
            best = inl
    for _ in range(2):
        if best.sum() < 3:
            break
        R = _kabsch(a[best], b[best])
        best = err(R) < p.rot_px
    n = int(best.sum())
    cells = {(int(u * 4 / w), int(v * 3 / h)) for u, v in b2[best]}
    out.update(inliers=n, inlier_ratio=round(n / len(a), 3), grid_cells=len(cells))
    for bad, why in ((n < p.rot_min_inliers, 'FEW_INLIERS'), (n / len(a) < p.rot_min_inlier_ratio, 'LOW_INLIER_RATIO'),
                     (len(cells) < p.rot_min_cells, 'POOR_COVERAGE')):
        if bad:
            out['reason'] = why
            return out
    R = _kabsch(a[best], b[best])                               # X_cur = R·X_ref
    Rb = T_bc[:3, :3] @ R.T @ T_bc[:3, :3].T                    # 기준 몸체에서 본 현재 몸체의 회전
    out.update(lost=False, reason='OK', yaw=math.atan2(Rb[1, 0], Rb[0, 0]),
               rot_deg=math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(Rb) - 1) / 2)))))
    return out
