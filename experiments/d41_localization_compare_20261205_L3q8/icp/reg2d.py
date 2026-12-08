"""2D Scan-to-Map 정합 비교용 정합기 모음 (연구 후보, 실차 코드 아님).

학습 메모
  * Scan-to-Map: 지금 스캔을 '저장 지도'에서 뽑은 점들에 맞춘다 → 지도 좌표의 자세가 나온다(누적 오차 없음).
    Scan-to-Scan(기존 d28/d5 주행계)은 직전 스캔에 맞춰 '이동량'만 얻고 오차가 쌓인다. 여기서는 앞의 것만 다룬다.
  * p2p, p2l 은 기존 d5 PLICP 후보(`plicp_odom_core.py`)의 함수를 그대로 부른다(재사용, 파일은 읽기만).
    2D 에서는 '점-평면' 이 곧 '점-직선' 이다.
  * gicp / vgicp / ndt 는 라이브러리(PCL·fast_gicp)가 아니라 원리를 확인하려고 여기서 만든 작은 2D 구현이다.
    결과를 그 라이브러리들의 성능으로 옮기지 않는다.
"""
import math
import sys
import time
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

sys.dont_write_bytecode = True
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'experiments/d5_p1_gz_20261129_J2w6/p1/localization'))
import plicp_odom_core as core  # noqa: E402

METHODS = ('p2p', 'p2l', 'gicp', 'vgicp', 'ndt')
wrap = core.wrap_angle


def cov2d(pts, tree, k=8, eps=0.02):
    """이웃 k점의 PCA. 반환: (법선, 유효, 평면화한 공분산). GICP 는 '벽 방향은 헐겁게, 법선 방향은 빡빡하게' 둔다."""
    d, i = tree.query(pts, k=min(k, len(pts)))
    nb = pts[i] - pts[i].mean(axis=1, keepdims=True)
    C = np.einsum('nki,nkj->nij', nb, nb) / i.shape[1]
    w, v = np.linalg.eigh(C)
    normal = v[:, :, 0]
    valid = (d[:, -1] < 0.6) & (w[:, 0] < 0.5 * w[:, 1] + 1e-12)
    P = np.einsum('ni,nj->nij', v[:, :, 1], v[:, :, 1]) + eps * np.einsum('ni,nj->nij', normal, normal)
    return normal, valid, P


class Target:
    """지도 점군에서 정합에 필요한 것을 한 번만 만든다."""

    def __init__(self, pts, voxel=0.4):
        self.pts = pts
        self.tree = cKDTree(pts)
        self.normals, self.nvalid, self.cov = cov2d(pts, self.tree)
        # 복셀 분포(VGICP, NDT): 칸마다 평균·공분산
        key = np.floor(pts / voxel).astype(np.int64)
        uniq, inv = np.unique(key, axis=0, return_inverse=True)
        mean, cov = [], []
        for j in range(len(uniq)):
            q = pts[inv == j]
            if len(q) < 3:
                continue
            m = q.mean(0)
            c = (q - m).T @ (q - m) / len(q)
            w, v = np.linalg.eigh(c)
            w = np.maximum(w, max(1e-4, 0.01 * w[1]))
            mean.append(m)
            cov.append(v @ np.diag(w) @ v.T)
        self.vmean = np.array(mean)
        self.vcov = np.array(cov)
        self.vtree = cKDTree(self.vmean)


def compose(T, d):
    c, s = math.cos(d[2]), math.sin(d[2])
    D = np.array([[c, -s, d[0]], [s, c, d[1]], [0, 0, 1.0]])
    return D @ T


def gauss_newton(src, scov, tgt, T, mode, max_iter=40):
    """분포-분포(gicp, vgicp) 또는 점-분포(ndt) 잔차를 Gauss-Newton 으로 푼다."""
    H = np.zeros((3, 3))
    n_in = 0
    it = 0
    for it in range(1, max_iter + 1):
        R = T[:2, :2]
        p = src @ R.T + T[:2, 2]
        if mode == 'gicp':
            d, j = tgt.tree.query(p)
            mask = d < 0.35
            q = tgt.pts[j]
            M = tgt.cov[j] + R @ scov @ R.T
        else:
            d, j = tgt.vtree.query(p)
            mask = d < 0.6
            q = tgt.vmean[j]
            M = tgt.vcov[j] + (R @ scov @ R.T * 0.01 if mode == 'vgicp' else 0.0)
        n_in = int(mask.sum())
        if n_in < 12:
            break
        r = (p - q)[mask]
        W = np.linalg.inv(M[mask] + np.eye(2) * 1e-4)
        J = np.zeros((n_in, 2, 3))
        J[:, 0, 0] = J[:, 1, 1] = 1.0
        J[:, 0, 2] = -p[mask, 1]
        J[:, 1, 2] = p[mask, 0]
        e2 = np.einsum('ni,nij,nj->n', r, W, r)
        if mode == 'ndt':
            k = np.exp(-0.5 * np.minimum(e2, 50.0)) + 0.05          # 분포에서 먼 점의 영향을 낮춘다
        else:
            k = np.minimum(1.0, 3.0 / np.maximum(np.sqrt(e2), 1e-9))   # Huber
        JW = np.einsum('n,nij,nik->njk', k, J, W)
        H = np.einsum('nij,njk->ik', JW, J)
        b = -np.einsum('nij,nj->i', JW, r)
        dx = np.linalg.solve(H + np.diag([1e-3, 1e-3, 1e-3]) * max(1.0, np.trace(H) * 1e-4), b)
        lim = max(math.hypot(dx[0], dx[1]) / 0.2, abs(dx[2]) / 0.25, 1.0)
        dx /= lim
        T = compose(T, dx)
        if math.hypot(dx[0], dx[1]) + abs(dx[2]) < 1e-5:
            break
    return T, dict(iters=it, inliers=n_in)


def register(method, src, tgt, init):
    """src: 로봇 좌표 점, init: (x, y, yaw) 지도 좌표 초기값. 반환 dict(pose, ms, iters, inlier_frac, lam_min)."""
    T0 = core.se2_to_mat(*init)
    t = time.perf_counter()
    if method in ('p2p', 'p2l'):
        # 기존 함수는 전체 거리 행렬을 쓰므로 지도에서 초기 위치 주변만 잘라 준다.
        near = np.asarray(sorted(set().union(*map(set, tgt.tree.query_ball_point(src @ T0[:2, :2].T + T0[:2, 2], 1.0)))), dtype=int)
        if len(near) < 20:
            return dict(pose=init, ms=0.0, iters=0, inlier_frac=0.0, lam_min=0.0)
        if method == 'p2p':
            T, info = core._icp_p2p_fallback(src, tgt.pts[near], T0, max_iter=40, max_dist=0.35)
        else:
            cfg = core.PlIcpConfig(max_icp_iterations=40)
            T, info = core.solve_plicp(src, tgt.pts[near], tgt.normals[near], tgt.nvalid[near], T0, cfg)
    else:
        stree = cKDTree(src)
        _, _, scov = cov2d(src, stree, k=6)
        T, info = gauss_newton(src, scov, tgt, T0, method)
    ms = (time.perf_counter() - t) * 1e3
    pose = core.mat_to_se2(T)
    frac, lam = observability(src, tgt, T)
    return dict(pose=pose, ms=ms, iters=info['iters'], inlier_frac=frac, lam_min=lam)


def observability(src, tgt, T):
    """모든 방법에 같은 잣대: 최종 자세의 점-직선 Hessian 병진 블록 최소 고유값 / 대응점 수(0~0.5).
    0 에 가까우면 그 방향(복도 길이 방향 등)은 스캔만으로 정해지지 않는다(Zhang·Kaess·Singh 2016 의 고유값 판정과 같은 생각)."""
    p = src @ T[:2, :2].T + T[:2, 2]
    d, j = tgt.tree.query(p)
    mask = (d < 0.2) & tgt.nvalid[j]
    if mask.sum() < 12:
        return float((d < 0.2).mean()), 0.0
    n = tgt.normals[j[mask]]
    H = n.T @ n / mask.sum()
    return float((d < 0.2).mean()), float(np.linalg.eigvalsh(H)[0])
