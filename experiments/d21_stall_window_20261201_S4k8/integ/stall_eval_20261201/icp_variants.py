"""[12-01 연구, 미적용] 배포 판 점-점 추정기의 대응점 처리만 바꾼 변형과, 점-선 관측성(Hessian) 계산.

배포 판을 상속해 `icp_2d`만 다시 쓴다. 키프레임·속도 필터·발행 값은 그대로다. 실차·배포 묶음에는 들어가지 않는다.
학습 메모
  - 잘라내기(trim): 가까운 순 85 %만 쓴다. 특징(앞뒤 이동을 알려 주는 면)의 대응은 이동이 반영되지 않은 초기 추정에서 거리가 커서
    잘려 나가기 쉽다.
  - Huber: 점을 버리지 않고 먼 대응의 가중치를 줄인다.  MAD식: 비율 대신 '중앙값의 몇 배'를 넘는 대응만 버린다.
  - Hessian: 법선 n인 면 위의 점 p는 (n_x, n_y, n·Jp) 방향의 이동만 알려 준다. 합친 행렬의 작은 고윳값 방향은 관측되지 않는다.
"""
import math

import numpy as np
from limo_capstone import lidar_scan_matcher_odom_node as M

VARIANTS = ('trim85', 'trim95', 'trim100', 'huber', 'mad')
HUBER_D, MAD_K, FLOOR = 0.03, 2.5, 0.03


def make(variant):
    node = Variant()
    node.variant = variant
    return node


class Variant(M.LidarScanMatcherOdomNode):
    variant = 'trim85'
    last = None                       # (대응점의 원 좌표, 사용 여부, 변환된 좌표, 짝 좌표, 거리)

    def weights(self, dist):
        """거리 배열 → 가중치(0 = 버림)."""
        if self.variant.startswith('trim'):
            pct = float(self.variant[4:])
            if pct < 99.9:
                keep = dist ** 2 <= np.percentile(dist ** 2, pct)
                if keep.sum() >= 10:
                    return keep.astype(float)
            return np.ones_like(dist)
        if self.variant == 'huber':
            return np.minimum(1.0, HUBER_D / np.maximum(dist, 1e-9))
        keep = dist <= max(MAD_K * float(np.median(dist)), FLOOR)
        return keep.astype(float) if keep.sum() >= 10 else np.ones_like(dist)

    def icp_2d(self, src_pts, dst_pts, init_T):
        T = init_T.copy()
        count = 0
        for _ in range(self.max_iter):
            moved = src_pts @ T[:2, :2].T + T[:2, 2]
            d2 = np.sum((moved[:, None, :] - dst_pts[None, :, :]) ** 2, axis=2)
            nn = np.argmin(d2, axis=1)
            dist = np.sqrt(d2[np.arange(len(src_pts)), nn])
            idx = np.where(dist < self.max_dist)[0]
            count = len(idx)
            if count < 12:
                break
            w = self.weights(dist[idx])
            p, q = moved[idx], dst_pts[nn[idx]]
            pm = (w[:, None] * p).sum(0) / w.sum()
            qm = (w[:, None] * q).sum(0) / w.sum()
            H = ((p - pm) * w[:, None]).T @ (q - qm)
            U, _, Vt = np.linalg.svd(H)
            R = Vt.T @ U.T
            if np.linalg.det(R) < 0:
                Vt[1, :] *= -1
                R = Vt.T @ U.T
            t = qm - R @ pm
            D = np.eye(3)
            D[:2, :2], D[:2, 2] = R, t
            T = D @ T
            used = np.zeros(len(src_pts), bool)
            used[idx[w > 0.5]] = True
            valid = np.zeros(len(src_pts), bool)
            valid[idx] = True
            self.last = (src_pts, used, valid, moved, nn, dist)
            if math.hypot(t[0], t[1]) + abs(math.atan2(R[1, 0], R[0, 0])) < 1e-4:
                break
        self.last_inliers = float(count)
        return T


def normals(pts, half=4, max_step=0.30):
    """스캔 순서의 점들에서 국소 직선 법선. 직선으로 보이지 않는 곳은 (0,0)과 False."""
    n = np.zeros_like(pts)
    ok = np.zeros(len(pts), bool)
    for i in range(half, len(pts) - half):
        p = pts[i - half:i + half + 1]
        if np.max(np.linalg.norm(np.diff(p, axis=0), axis=1)) > max_step:
            continue
        w, v = np.linalg.eigh(np.cov((p - p.mean(0)).T))
        if w[1] > 0 and w[0] / w[1] <= 0.2:
            n[i], ok[i] = v[:, 0], True
    return n, ok


def observability(key_pts, nn, valid, moved, dist):
    """점-선 Hessian. 반환 (전방 정보/점, 최소 고윳값/점, 전방 표준편차[m] 추정) — 회전은 소거(Schur)한다."""
    n, ok = normals(key_pts)
    use = valid & ok[nn]
    if use.sum() < 20:
        return None
    q = key_pts[nn[use]]
    nv = n[nn[use]]
    p = moved[use]
    J = np.column_stack([nv, nv[:, 0] * -p[:, 1] + nv[:, 1] * p[:, 0]])
    H = J.T @ J
    if H[2, 2] <= 1e-9:
        return None
    S = H[:2, :2] - np.outer(H[:2, 2], H[2, :2]) / H[2, 2]
    r = np.sum((p - q) * nv, axis=1)
    sigma2 = float(np.median(r ** 2) / 0.455)             # 정규분포에서 중앙 제곱 = 0.455 σ²
    N = int(use.sum())
    ev = np.linalg.eigvalsh(S)
    inv_xx = np.linalg.pinv(S)[0, 0]
    return float(S[0, 0] / N), float(ev[0] / N), float(math.sqrt(max(sigma2 * inv_xx, 0.0)))
