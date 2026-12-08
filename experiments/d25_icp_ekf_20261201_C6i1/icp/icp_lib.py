"""[Claude-06 d25] 2D LiDAR 오도메트리 비교 라이브러리(ROS 없음).
baseline = 원본 노드(baseline_node_6e8246a7.py)의 scan_to_points·icp_2d를 소스에서 그대로 꺼내 쓴다. 키프레임·속도 필터는 on_scan과 같은 식.
변형(각각 하나씩만 켠다): gyro(초기 회전 예측) / p2l(점-직선) / huber(Huber IRLS) / rel(차체 상대 이동 twist) / lever(장착 x 오프셋 값).
매개변수는 실행 전에 고정했고 결과를 보고 바꾸지 않았다."""
import ast
import math
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

SRC = (Path(__file__).parent / 'baseline_node_6e8246a7.py').read_text()
_cls = next(n for n in ast.parse(SRC).body if isinstance(n, ast.ClassDef))
_ns = {'np': np, 'math': math, 'LaserScan': object}
for _n in _cls.body:
    if isinstance(_n, ast.FunctionDef) and _n.name in ('scan_to_points', 'icp_2d'):
        exec(ast.get_source_segment(SRC, _n).replace('\n    ', '\n'), _ns)
base_points, base_icp = _ns['scan_to_points'], _ns['icp_2d']
for _n in ast.parse(SRC).body:
    if isinstance(_n, ast.FunctionDef) and _n.name in ('wrap_angle', 'mat_to_se2'):
        exec(ast.get_source_segment(SRC, _n), _ns)
wrap, se2 = _ns['wrap_angle'], _ns['mat_to_se2']

MAX_D, MAX_IT = 0.30, 18
HUBER_DELTA = 0.03          # m
NORMAL_NEIGH, NORMAL_GAP = 2, 0.25   # 법선: 앞뒤 2점, 이 거리 밖 이웃은 제외
DAMP = 1e-6


def T_of(x, y, a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, x], [s, c, y], [0, 0, 1.0]])


def normals(pts):
    """스캔 순서의 이웃으로 국소 직선 법선. 이웃이 모자라면 NaN."""
    n = len(pts)
    out = np.full((n, 2), np.nan)
    for i in range(n):
        j = [k for k in range(max(0, i - NORMAL_NEIGH), min(n, i + NORMAL_NEIGH + 1))
             if (pts[k, 0] - pts[i, 0]) ** 2 + (pts[k, 1] - pts[i, 1]) ** 2 < NORMAL_GAP ** 2]
        if len(j) < 3:
            continue
        q = pts[j] - pts[j].mean(0)
        c = q.T @ q
        w, v = np.linalg.eigh(c)
        if w[1] <= 0 or w[0] / w[1] > 0.2:        # 직선이 아닌 모서리·흩어짐
            continue
        out[i] = v[:, 0]
    return out


def correspond(T, src, dst):
    tr = src @ T[:2, :2].T + T[:2, 2]
    d2 = np.sum((tr[:, None, :] - dst[None, :, :]) ** 2, axis=2)
    nn = np.argmin(d2, axis=1)
    return tr, nn, d2[np.arange(len(src)), nn]


def trim(min_d2):
    idx = np.where(min_d2 < MAX_D ** 2)[0]
    if len(idx) < 12:
        return None
    keep = idx[min_d2[idx] <= np.percentile(min_d2[idx], 85.0)]
    return keep if len(keep) >= 10 else idx


def icp_p2l(src, dst, nrm, init):
    T = init.copy()
    inl = 0
    ok = np.isfinite(nrm[:, 0])
    dst_n, nr = dst[ok], nrm[ok]
    if len(dst_n) < 12:
        return T, 0
    for _ in range(MAX_IT):
        tr, nn, d2 = correspond(T, src, dst_n)
        inl = int((d2 < MAX_D ** 2).sum())
        keep = trim(d2)
        if keep is None:
            break
        p, q, m = tr[keep], dst_n[nn[keep]], nr[nn[keep]]
        r = np.sum(m * (p - q), axis=1)
        J = np.column_stack((m[:, 0], m[:, 1], p[:, 0] * m[:, 1] - p[:, 1] * m[:, 0]))
        H = J.T @ J + DAMP * np.eye(3)
        dx = -np.linalg.solve(H, J.T @ r)
        T = T_of(dx[0], dx[1], dx[2]) @ T
        if math.hypot(dx[0], dx[1]) + abs(dx[2]) < 1e-4:
            break
    return T, inl


def icp_huber(src, dst, init):
    T = init.copy()
    inl = 0
    for _ in range(MAX_IT):
        tr, nn, d2 = correspond(T, src, dst)
        idx = np.where(d2 < MAX_D ** 2)[0]
        inl = len(idx)
        if inl < 12:
            break
        p, q = tr[idx], dst[nn[idx]]
        d = np.sqrt(d2[idx])
        w = np.where(d <= HUBER_DELTA, 1.0, HUBER_DELTA / np.maximum(d, 1e-9))
        pm, qm = (w[:, None] * p).sum(0) / w.sum(), (w[:, None] * q).sum(0) / w.sum()
        U, _, Vt = np.linalg.svd((w[:, None] * (p - pm)).T @ (q - qm))
        R = Vt.T @ U.T
        if np.linalg.det(R) < 0:
            Vt[1, :] *= -1
            R = Vt.T @ U.T
        t = qm - R @ pm
        D = np.eye(3); D[:2, :2] = R; D[:2, 2] = t
        T = D @ T
        if math.hypot(t[0], t[1]) + abs(math.atan2(R[1, 0], R[0, 0])) < 1e-4:
            break
    return T, inl


def icp_p2l_huber(src, dst, nrm, init):
    T = init.copy()
    inl = 0
    ok = np.isfinite(nrm[:, 0])
    dst_n, nr = dst[ok], nrm[ok]
    if len(dst_n) < 12:
        return T, 0
    for _ in range(MAX_IT):
        tr, nn, d2 = correspond(T, src, dst_n)
        idx = np.where(d2 < MAX_D ** 2)[0]
        inl = len(idx)
        if inl < 12:
            break
        p, q, m = tr[idx], dst_n[nn[idx]], nr[nn[idx]]
        r = np.sum(m * (p - q), axis=1)
        w = np.where(np.abs(r) <= HUBER_DELTA, 1.0, HUBER_DELTA / np.maximum(np.abs(r), 1e-9))
        J = np.column_stack((m[:, 0], m[:, 1], p[:, 0] * m[:, 1] - p[:, 1] * m[:, 0]))
        dx = -np.linalg.solve(J.T @ (w[:, None] * J) + DAMP * np.eye(3), J.T @ (w * r))
        T = T_of(dx[0], dx[1], dx[2]) @ T
        if math.hypot(dx[0], dx[1]) + abs(dx[2]) < 1e-4:
            break
    return T, inl


def quality(T, src, dst, nrm, laser_x=0.103):
    """수렴 뒤 품질. 점-직선 선형화의 정보행렬(SE2 3x3), 병진 2x2, 회전을 소거한 병진 2x2, 잔차."""
    ok = np.isfinite(nrm[:, 0])
    if ok.sum() < 12:
        return None
    dn, nr = dst[ok], nrm[ok]
    tr, nn, d2 = correspond(T, src, dn)
    idx = np.where(d2 < MAX_D ** 2)[0]
    if len(idx) < 12:
        return None
    p, q, m = tr[idx], dn[nn[idx]], nr[nn[idx]]
    r = np.sum(m * (p - q), axis=1)
    c = T[:2, 2]                      # 회전 중심 = 현재 차체 원점(좌표 원점 선택에 따라 결합항이 달라진다)
    rel = p - c
    J = np.column_stack((m[:, 0], m[:, 1], rel[:, 0] * m[:, 1] - rel[:, 1] * m[:, 0]))
    H = J.T @ J
    n = len(idx)
    Htt = H[:2, :2]
    marg = Htt - np.outer(H[:2, 2], H[2, :2]) / max(H[2, 2], 1e-9)
    fwd = np.array([math.cos(math.atan2(T[1, 0], T[0, 0])), math.sin(math.atan2(T[1, 0], T[0, 0]))])

    def fwd_info(M):                  # 전진축의 '다른 방향을 몰라도 남는' 정보 = 1 / (M^-1)_ff
        w, v = np.linalg.eigh(M)
        w = np.maximum(w, 1e-6)
        return float(1.0 / (((v.T @ fwd) ** 2 / w).sum()))
    return dict(n=n, ratio=n / max(1, len(src)), res_med=float(np.median(np.abs(r))), res_p90=float(np.percentile(np.abs(r), 90)),
                hxx_tt=float(fwd @ Htt @ fwd) / n, fwd_tt=fwd_info(Htt) / n, fwd_se2=fwd_info(marg) / n,
                lmin_tt=float(np.linalg.eigvalsh(Htt)[0]) / n, lmin_se2=float(np.linalg.eigvalsh(marg)[0]) / n,
                sig_fwd=float(math.sqrt(max(np.sum(r * r) / max(1, n - 3), 1e-12) / max(fwd_info(marg), 1e-6))))


class Odom:
    def __init__(self, matcher='base', gyro=False, rel=False, laser_x=0.103, with_quality=False):
        self.matcher, self.gyro, self.rel, self.wq = matcher, gyro, rel, with_quality
        self.node = SimpleNamespace(laser_x_offset=laser_x, max_iter=MAX_IT, max_dist=MAX_D, last_inliers=0.0)
        self.kf = None
        self.T_okf, self.T_kfc, self.T = np.eye(3), np.eye(3), np.eye(3)
        self.prev_t, self.prev = None, (0.0, 0.0, 0.0)
        self.v = [0.0, 0.0, 0.0]
        self.kf_n = None

    def step(self, t, scan, dyaw_gyro=None):
        """scan: .ranges .angle_min .angle_increment .range_min .range_max, dyaw_gyro: 직전 스캔부터의 자이로 적분[rad] 또는 None."""
        t0 = time.perf_counter()
        pts = base_points(self.node, scan)
        if len(pts) < 20:
            return None
        if self.kf is None:
            self.kf, self.prev_t = pts, t
            self.kf_n = normals(pts) if (self.matcher.startswith('p2l') or self.wq) else None
            return dict(t=t, x=0.0, y=0.0, yaw=0.0, vx=0.0, vy=0.0, wz=0.0, inl=len(pts), q=None, ms=0.0, dx=0.0, dy=0.0)
        init = self.T_kfc.copy()
        if self.gyro and dyaw_gyro is not None:
            a = math.atan2(init[1, 0], init[0, 0]) + dyaw_gyro
            init = T_of(init[0, 2], init[1, 2], a)
        if self.matcher == 'base':
            self.T_kfc = base_icp(self.node, pts, self.kf, init)
            inl = self.node.last_inliers
        elif self.matcher == 'huber':
            self.T_kfc, inl = icp_huber(pts, self.kf, init)
        elif self.matcher == 'p2l':
            self.T_kfc, inl = icp_p2l(pts, self.kf, self.kf_n, init)
        else:
            self.T_kfc, inl = icp_p2l_huber(pts, self.kf, self.kf_n, init)
        q = quality(self.T_kfc, pts, self.kf, self.kf_n) if self.wq else None
        self.T = self.T_okf @ self.T_kfc
        prevT = self.T_prev if hasattr(self, 'T_prev') else np.eye(3)
        self.T_prev = self.T.copy()
        dxk, dyk, dak = se2(self.T_kfc)
        if math.hypot(dxk, dyk) >= 0.12 or abs(dak) >= 0.12:
            self.kf, self.T_okf, self.T_kfc = pts, self.T.copy(), np.eye(3)
            self.kf_n = normals(pts) if (self.matcher.startswith('p2l') or self.wq) else None
        x, y, yaw = se2(self.T)
        rx, ry, ra = se2(np.linalg.inv(prevT) @ self.T)      # 직전 차체 좌표에서 본 상대 이동
        dt = t - self.prev_t
        if 0.005 <= dt <= 0.5:
            if self.rel:                                    # SE2 로그: 원호의 차체 속도
                if abs(ra) > 1e-6:
                    k = ra / 2.0 / math.tan(ra / 2.0)
                    vx, vy = (k * rx + ra / 2 * ry) / dt, (-ra / 2 * rx + k * ry) / dt
                else:
                    vx, vy = rx / dt, ry / dt
                raw = (vx, vy, ra / dt)
            else:
                ddx, ddy = x - self.prev[0], y - self.prev[1]
                raw = ((math.cos(yaw) * ddx + math.sin(yaw) * ddy) / dt, (-math.sin(yaw) * ddx + math.cos(yaw) * ddy) / dt, wrap(yaw - self.prev[2]) / dt)
            self.v = [0.55 * a + 0.45 * b for a, b in zip(raw, self.v)]
            self.raw = raw
        self.prev_t, self.prev = t, (x, y, yaw)
        return dict(t=t, x=x, y=y, yaw=yaw, vx=self.v[0], vy=self.v[1], wz=self.v[2], raw=getattr(self, 'raw', (0, 0, 0)), inl=inl, q=q,
                    ms=(time.perf_counter() - t0) * 1000.0, dx=rx, dy=ry, da=ra, dt=dt)


VARIANTS = {'base': {}, 'gyro': {'gyro': True}, 'p2l': {'matcher': 'p2l'}, 'huber': {'matcher': 'huber'}, 'rel': {'rel': True},
            'lever0': {'laser_x': 0.0}, 'lever15': {'laser_x': 0.153}, 'combo': {'matcher': 'p2lh', 'gyro': True}, 'p2l_gyro': {'matcher': 'p2l', 'gyro': True}}
