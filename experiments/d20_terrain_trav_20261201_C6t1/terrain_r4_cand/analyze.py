"""깊이 1장 → 국소 지면 추적 기반 지형 격자(ROS 없음). 연구용 — 주행·정지 판단에 연결하지 않는다.

[원리]
  전역 평면 하나를 쓰지 않는다. 로봇 가까이의 기대 바닥에서 시작해, 격자 행을 가까운 곳부터 훑으며 '이미 지면으로 인정한 이웃 칸'에
  국소 평면을 맞춰 다음 칸의 높이를 예측한다. 예측과 맞으면 지면을 이어 가므로 경사로(연속)는 따라가고, 계단·턱(불연속)은 끊긴다.
  점이 없는 칸은 예측 지면 위의 점을 영상에 투영해 이유를 가른다: 광선이 지면 아래로 지나감(SEE_BELOW) / 앞의 것에 가림(OCCLUDED) /
  측정 없음(NO_DATA) / 화각·거리 밖(BLIND). **어느 것도 안전으로 치지 않는다.**

[r3 추가 검사 — 모두 '안전'을 줄이는 방향]
  ① 표면 검증: 지면으로 이은 칸의 표면 위 5×5 표본을 영상에 투영해, 광선이 표면을 뚫고 아래에서 끝나면 위험(SEE_BELOW),
     표면에 닿은 비율이 모자라면 PARTIAL(모름). 칸에 들어온 점의 일부가 올라와 있으면 위험(RAISED).
     가까운 쪽·먼 쪽 지면 평면 **둘 다**와 어긋나야 위험이다.
  ② 근거리 바닥 검사: 사각 바로 너머의 바닥이 몸체의 바닥면과 어긋나면(장착 보정·높이 오차 또는 바로 앞의 지형 변화) 그 프레임은 FREE를 내지 않는다.
  ③ 거리 불확실: 검사 허용 각 오차만큼 위험이 실제보다 멀게 보일 수 있으므로, 위험 칸의 로봇 쪽 해당 거리 안은 FREE로 두지 않는다.

[한계]
  - 카메라 사각(약 0.3~0.5 m 이내)은 판정하지 않는다(BLIND).
  - 낮은 카메라에서는 급한 내려가는 계단의 아랫단이 보이지 않는다 → SEE_BELOW/NO_DATA로만 보이며 계단과 낭떠러지·유리를 구분하지 못한다.
  - 경사의 절대값은 IMU 중력이 있어야 하며, 로봇 몸체 기준 상대 경사는 카메라 pitch 보정 오차만큼 틀린다.
  - 허용 경사각은 정하지 않는다. 한도를 주지 않으면 경사 칸은 '주행 가능 확인'이 아니다.
  - 문턱값은 합성 시험용 후보이며 실제 센서·차체·제동거리로 검증되지 않았다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

from geometry import Camera, slope_angles

# 칸 분류
INVALID, BLIND, NO_DATA, OCCLUDED, GROUND, SLOPE, ROUGH, RAISED, LOWERED, SEE_BELOW, DETACHED, PARTIAL = range(12)
NAMES = ('INVALID', 'BLIND', 'NO_DATA', 'OCCLUDED', 'GROUND', 'SLOPE', 'ROUGH', 'RAISED', 'LOWERED', 'SEE_BELOW', 'DETACHED', 'PARTIAL')
HAZARD = (ROUGH, RAISED, LOWERED, SEE_BELOW)
# costmap 값(nav_msgs/OccupancyGrid 관례): 0 통행 확인, 100 위험, -1 모름
FREE, LETHAL, UNKNOWN = 0, 100, -1


@dataclass(frozen=True)
class Params:
    x_min: float = 0.25
    x_max: float = 1.85
    y_half: float = 0.60
    cell: float = 0.05
    stride: int = 2
    near_clip: float = 0.20             # 센서 유효 깊이
    far_clip: float = 3.0
    min_points: int = 4                 # 칸을 판정하는 데 필요한 점 수
    seed_tol: float = 0.03              # 출발 지면: 기대 바닥(floor_z)과의 차
    seed_depth: float = 0.30            # 첫 지면이 보이기 시작한 곳부터 이 거리까지만 출발 후보
    step_tol: float = 0.025             # 예측 지면과의 차가 이보다 크면 불연속
    fit_back: int = 6                   # 예측에 쓰는 뒤쪽 행 수
    fit_side: int = 3                   # 좌우 열 수
    max_gap_m: float = 0.15             # 지면을 이어 갈 수 있는 빈 구간
    max_link_slope_deg: float = 25.0    # 지면으로 이어 가는 국소 평면의 몸체 기준 기울기 상한(이보다 급하면 연결하지 않음)
    flat_deg: float = 3.0               # 이하면 GROUND, 초과면 SLOPE
    rough_m: float = 0.012              # 국소 평면에 대한 점 잔차 표준편차가 이보다 크면 ROUGH
    see_margin: float = 0.05            # 광선이 예측 지면보다 이만큼(높이 환산) 아래로 지나가면 SEE_BELOW
    see_frac: float = 0.5
    max_slope_up_deg: Optional[float] = None       # 확정되지 않음. None이면 경사 칸은 FREE가 아니다
    max_slope_down_deg: Optional[float] = None
    max_slope_cross_deg: Optional[float] = None
    # [r3] 표면 검증. 허용 차 0.015 m: 실차 정지 바닥 1장의 높이 산포 99 % 값(1.05 m에서 약 0.010 m, pitch_study_r1)보다 크게 둔 후보
    surface_check: bool = True
    surf_tol: float = 0.015
    surf_samples: int = 5
    surf_hit_frac: float = 0.20         # 표본의 이 비율 이상이 어긋나면 위험
    surf_confirm_frac: float = 0.70     # 표본의 이 비율 이상이 표면에 닿아야 확인
    surf_below_points: bool = True       # [r4 후보] 칸의 점이 두 기준면보다 surf_tol 넘게 낮은 비율이 surf_hit_frac 이상이면 위험(올라온 것 검사와 대칭, 같은 값)
    # [r3] 근거리 바닥 검사(보정 점검의 기존 한도 1°·8 mm를 그대로 쓴다)
    near_gate: bool = True
    near_x_min: float = 0.45
    near_x_max: float = 0.80
    near_y_half: float = 0.30
    near_max_deg: float = 1.0
    near_max_offset_m: float = 0.008
    near_min_cell_frac: float = 0.40
    # [r3] 거리 불확실: 위 검사를 통과해도 남을 수 있는 각 오차. 0이면 끔
    range_unc_deg: float = 1.0

    def check(self):
        assert 0 < self.step_tol <= 0.1 and self.cell > 0.01 and self.x_max > self.x_min >= 0 and self.stride >= 1
        assert self.min_points >= 1 and self.fit_back >= 2 and 0 < self.see_frac <= 1


def _empty(p: Params, reason: str):
    nx, ny = grid_shape(p)
    return {'ok': False, 'reason': reason, 'cls': np.full((nx, ny), INVALID, np.int8), 'cost': np.full((nx, ny), UNKNOWN, np.int8),
            'z': np.full((nx, ny), np.nan), 'ref_z': np.full((nx, ny), np.nan), 'slope_long': np.full((nx, ny), np.nan),
            'slope_cross': np.full((nx, ny), np.nan), 'rough': np.full((nx, ny), np.nan), 'count': np.zeros((nx, ny), int),
            'summary': {'state': 'INVALID', 'reason': reason}, 'gravity_used': False}


def grid_shape(p: Params):
    return int(round((p.x_max - p.x_min) / p.cell)), int(round(2 * p.y_half / p.cell))


def cell_centers(p: Params):
    nx, ny = grid_shape(p)
    return p.x_min + (np.arange(nx) + 0.5) * p.cell, -p.y_half + (np.arange(ny) + 0.5) * p.cell


def bin_points(depth, cam: Camera, p: Params, rays=None):
    """깊이 영상 → 칸별 (점 수, 중앙·10%·90% 높이, 점 배열). GPU 병렬화 대상 구간: 화소별 변환과 칸 산포(scatter)."""
    d = depth[::p.stride, ::p.stride]
    if rays is None:
        rays = cam.rays(p.stride)
    ok = np.isfinite(d) & (d >= p.near_clip) & (d <= p.far_clip)
    pts = cam.translation + rays[ok] * d[ok][:, None]
    nx, ny = grid_shape(p)
    ix = np.floor((pts[:, 0] - p.x_min) / p.cell).astype(np.int64)
    iy = np.floor((pts[:, 1] + p.y_half) / p.cell).astype(np.int64)
    inside = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
    pts, idx = pts[inside], (ix * ny + iy)[inside]
    order = np.lexsort((pts[:, 2], idx))
    pts, idx = pts[order], idx[order]
    count = np.bincount(idx, minlength=nx * ny)
    start = np.concatenate(([0], np.cumsum(count)[:-1]))
    med = np.full(nx * ny, np.nan)
    low = np.full(nx * ny, np.nan)
    high = np.full(nx * ny, np.nan)
    has = count > 0
    med[has] = pts[start[has] + count[has] // 2, 2]
    low[has] = pts[start[has] + count[has] // 10, 2]
    high[has] = pts[start[has] + (count[has] * 9) // 10, 2]
    return count.reshape(nx, ny), med.reshape(nx, ny), low.reshape(nx, ny), high.reshape(nx, ny), pts, start, count, ok


def _fit(xs, ys, zs):
    """z = a·x + b·y + c 최소제곱. 점이 한 줄이면 해당 방향 기울기를 0으로 둔다."""
    xm, ym, zm = xs.mean(), ys.mean(), zs.mean()
    dx, dy, dz = xs - xm, ys - ym, zs - zm
    sxx, syy, sxy = dx @ dx, dy @ dy, dx @ dy
    sxz, syz = dx @ dz, dy @ dz
    lam = 1e-4 * len(xs) * 0.05 ** 2          # 약한 정칙화: 관측 범위가 좁으면 평평하다고 본다
    det = (sxx + lam) * (syy + lam) - sxy * sxy
    a = (sxz * (syy + lam) - syz * sxy) / det
    b = (syz * (sxx + lam) - sxz * sxy) / det
    return a, b, zm - a * xm - b * ym


def analyze(depth, cam: Optional[Camera], p: Params = Params(), up=None, floor_z: float = 0.0, rays=None) -> dict:
    """depth [m] (NaN = 측정 없음) → 격자 결과. cam이 없거나 잘못되면(=TF·CameraInfo 무효) 전부 INVALID/UNKNOWN.

    up: base 좌표의 중력 반대 방향(IMU). None이면 몸체 기준 경사만 내고 절대 경사는 '모름' → 경사 칸은 FREE가 아니다."""
    p.check()
    if cam is None or not cam.valid():
        return _empty(p, 'CAMERA_OR_TF_INVALID')
    if depth is None:
        return _empty(p, 'DEPTH_MISSING')
    depth = np.asarray(depth, float)
    if depth.shape != (cam.height, cam.width):
        return _empty(p, 'DEPTH_SHAPE_MISMATCH')
    if up is not None:
        up = np.asarray(up, float)
        if up.shape != (3,) or not np.isfinite(up).all() or not 0.9 < np.linalg.norm(up) < 1.1 or up[2] < 0.5:
            return _empty(p, 'GRAVITY_INVALID')
        up = up / np.linalg.norm(up)
    count, med, low, high, pts, start, flat_count, ok = bin_points(depth, cam, p, rays)
    if ok.mean() < 0.01:
        return _empty(p, 'DEPTH_NO_VALID_PIXELS')
    nx, ny = count.shape
    xs, ys = cell_centers(p)
    cls = np.full((nx, ny), NO_DATA, np.int8)
    ground = np.zeros((nx, ny), bool)
    ref = np.full((nx, ny), np.nan)
    sl = np.full((nx, ny), np.nan)
    sc = np.full((nx, ny), np.nan)
    rough = np.full((nx, ny), np.nan)
    seen = count >= p.min_points
    max_link = math.tan(math.radians(p.max_link_slope_deg))
    gap_rows = max(1, int(round(p.max_gap_m / p.cell)))
    first_ground_x = None
    for i in range(nx):
        i0 = max(0, i - p.fit_back)
        for j in range(ny):
            j0, j1 = max(0, j - p.fit_side), min(ny, j + p.fit_side + 1)
            gi, gj = np.nonzero(ground[i0:i, j0:j1])
            pred, plane = None, None
            if len(gi) >= 3 and (i - (i0 + gi.max())) <= gap_rows:
                gx, gy, gz = xs[i0 + gi], ys[j0 + gj], med[i0 + gi, j0 + gj]
                a, b, c = _fit(gx, gy, gz)
                plane = (a, b, c)
                pred = a * xs[i] + b * ys[j] + c
            seeding = first_ground_x is None or xs[i] - first_ground_x <= p.seed_depth
            if pred is None and seeding:
                pred = floor_z
            ref[i, j] = np.nan if pred is None else pred
            if not seen[i, j]:
                continue
            z = med[i, j]
            if pred is None:
                cls[i, j] = DETACHED                 # 점은 있으나 이어진 지면이 없다
                continue
            tol = p.seed_tol if plane is None else p.step_tol
            if abs(z - pred) <= tol:
                if plane is not None and math.hypot(plane[0], plane[1]) > max_link:
                    cls[i, j] = DETACHED
                    continue
                # [r2] 칸 안의 높이 폭이 국소 기울기로 설명되는 것보다 크면 턱·벽면이 섞인 칸이다. 중간 높이 점으로 지면이
                # 이어져 낮은 계단을 경사로 따라 올라가지 않게(r1 stairs_up_05_30의 false safe) 지면으로 인정하지 않는다.
                slope_span = 0.0 if plane is None else math.hypot(plane[0], plane[1]) * p.cell
                if high[i, j] - low[i, j] > p.step_tol + slope_span:
                    cls[i, j] = ROUGH
                    continue
                ground[i, j] = True
                cls[i, j] = GROUND
                if first_ground_x is None:
                    first_ground_x = xs[i]
            else:
                cls[i, j] = RAISED if z > pred else LOWERED
        # 같은 행에서 옆 칸과 이어지는 지면(좌우로 시작하는 경사·가려진 열)은 다음 행의 예측에 반영된다
    # ---- 지면이 이어지지 않은 칸의 높이를 바닥 기준으로 보완: 예측이 없으면 DETACHED 유지 ----
    # ---- 국소 평면 경사·거칠기 ----
    for i, j in zip(*np.nonzero(ground)):
        i0, i1, j0, j1 = max(0, i - 2), min(nx, i + 3), max(0, j - 2), min(ny, j + 3)
        gi, gj = np.nonzero(ground[i0:i1, j0:j1])
        if len(gi) < 6 or gi.max() == gi.min() or gj.max() == gj.min():
            continue
        a, b, c = _fit(xs[i0 + gi], ys[j0 + gj], med[i0 + gi, j0 + gj])
        k = i * ny + j
        seg = pts[start[k]:start[k] + flat_count[k]]
        res = seg[:, 2] - (a * seg[:, 0] + b * seg[:, 1] + c)
        lo, hi = int(0.05 * len(res)), max(int(0.95 * len(res)), 1)
        rough[i, j] = float(np.std(np.sort(res)[lo:hi]))
        n = np.array([-a, -b, 1.0])
        long_, cross, _ = slope_angles(n, up if up is not None else np.array([0.0, 0.0, 1.0]))
        sl[i, j], sc[i, j] = math.degrees(long_), math.degrees(cross)
        if rough[i, j] > p.rough_m:
            cls[i, j] = ROUGH
        elif max(abs(sl[i, j]), abs(sc[i, j])) > p.flat_deg:
            cls[i, j] = SLOPE
    # ---- 점이 없는 칸의 이유 ----
    empty = ~seen
    if empty.any():
        ei, ej = np.nonzero(empty)
        # 예측 지면 높이: 추적 중이면 ref, 아니면 같은 열의 마지막 지면 높이, 그것도 없으면 floor_z
        zr = ref[ei, ej].copy()
        for k in np.nonzero(~np.isfinite(zr))[0]:
            col = np.nonzero(ground[:ei[k], ej[k]])[0]
            zr[k] = med[col[-1], ej[k]] if len(col) else floor_z
        offs = np.array([(dx, dy) for dx in (-0.3, 0.0, 0.3) for dy in (-0.3, 0.0, 0.3)]) * p.cell
        q = np.zeros((len(ei) * len(offs), 3))
        q[:, 0] = (xs[ei][:, None] + offs[:, 0]).ravel()
        q[:, 1] = (ys[ej][:, None] + offs[:, 1]).ravel()
        q[:, 2] = np.repeat(zr, len(offs))
        u, v, zc = cam.project(q)
        ui, vi = np.round(u).astype(np.int64), np.round(v).astype(np.int64)
        in_view = (zc >= p.near_clip) & (zc <= p.far_clip) & (ui >= 0) & (ui < cam.width) & (vi >= 0) & (vi < cam.height)
        meas = np.full(len(q), np.nan)
        meas[in_view] = depth[vi[in_view], ui[in_view]]
        valid = in_view & np.isfinite(meas) & (meas >= p.near_clip) & (meas <= p.far_clip)
        # 측정 점이 예측 지면점보다 광선을 따라 더 갔을 때의 높이: cam_z + (q_z - cam_z) * meas/zc
        t_ratio = np.where(valid, meas / np.maximum(zc, 1e-6), 1.0)
        z_hit = cam.translation[2] + (q[:, 2] - cam.translation[2]) * t_ratio
        below = valid & (z_hit < q[:, 2] - p.see_margin)
        nearer = valid & (z_hit > q[:, 2] + p.see_margin)
        shape = (len(ei), len(offs))
        n_view = in_view.reshape(shape).sum(1)
        n_below, n_near = below.reshape(shape).sum(1), nearer.reshape(shape).sum(1)
        for k, (i, j) in enumerate(zip(ei, ej)):
            if n_view[k] < len(offs) // 2 + 1:
                cls[i, j] = BLIND
            elif n_below[k] >= p.see_frac * n_view[k]:
                cls[i, j] = SEE_BELOW
            elif n_near[k] >= p.see_frac * n_view[k]:
                cls[i, j] = OCCLUDED
            else:
                cls[i, j] = NO_DATA
    # ---- costmap(연구 출력): FREE는 관측된 평지, 또는 중력·한도가 모두 있고 한도 안인 경사만 ----
    if p.surface_check:
        verify_surface(depth, cam, p, cls, ground, med, xs, ys, floor_z, pts, start, flat_count)
    cost = np.full((nx, ny), UNKNOWN, np.int8)
    cost[np.isin(cls, HAZARD)] = LETHAL
    if up is not None:
        cost[(cls == GROUND) & np.isfinite(sl)] = FREE
        limits = (p.max_slope_up_deg, p.max_slope_down_deg, p.max_slope_cross_deg)
        if all(v is not None for v in limits):
            within = (cls == SLOPE) & (sl <= limits[0]) & (-sl <= limits[1]) & (np.abs(sc) <= limits[2])
            cost[within] = FREE
    near = None
    if p.near_gate:
        near = near_floor_check(p, count, med, xs, ys, floor_z)
        if not near['ok']:
            cost[cost == FREE] = UNKNOWN
    if p.range_unc_deg > 0:
        shadow_hazards(cost, p, cam, xs, floor_z)
    out = {'ok': True, 'reason': 'OK', 'cls': cls, 'cost': cost, 'z': np.where(seen, med, np.nan), 'ref_z': ref, 'slope_long': sl,
           'slope_cross': sc, 'rough': rough, 'count': count, 'gravity_used': up is not None}
    out['near_floor'] = near
    out['summary'] = summarize(out, p, floor_z)
    out['summary']['near_floor'] = None if near is None else near['reason']
    if near is not None and not near['ok'] and out['summary']['state'] != 'HAZARD':
        out['summary']['state'] = 'UNVERIFIED_MOUNT_OR_NEAR_TERRAIN'
    return out


def _fit_many(x, y, z, w):
    """창 여러 개를 한 번에: _fit 과 같은 식을 행마다. x, y, z, w(bool) 모양 (n, m). 반환 (n, 3), 점 수 (n,)."""
    cnt = w.sum(1)
    c_ = np.maximum(cnt, 1)
    zz = np.where(w, z, 0.0)
    xm, ym, zm = (x * w).sum(1) / c_, (y * w).sum(1) / c_, zz.sum(1) / c_
    dx, dy, dz = (x - xm[:, None]) * w, (y - ym[:, None]) * w, (zz - zm[:, None]) * w
    sxx, syy, sxy = (dx * dx).sum(1), (dy * dy).sum(1), (dx * dy).sum(1)
    sxz, syz = (dx * dz).sum(1), (dy * dz).sum(1)
    lam = 1e-4 * cnt * 0.05 ** 2
    det = (sxx + lam) * (syy + lam) - sxy * sxy
    det = np.where(det > 0, det, 1.0)
    a = (sxz * (syy + lam) - syz * sxy) / det
    b = (syz * (sxx + lam) - sxz * sxy) / det
    return np.stack((a, b, zm - a * xm - b * ym), 1), cnt


def _window_planes(gi, gj, rows, p: Params, base, med, xs, ys):
    """칸마다 [i+rows.start, i+rows.stop) × [j−fit_side, j+fit_side] 의 지면 칸에 평면을 맞춘다.

    낮은 장애물 칸이 기준 평면을 끌어올리지 않게: 맞춘 뒤 잔차(중앙값 기준)가 surf_tol/2를 넘는 칸을 빼고 두 번 다시 맞춘다
    (3칸 미만이 되면 처음 맞춤). 반환 (n, 3), 맞출 수 있었는가 (n,)."""
    nx, ny = base.shape
    di, dj = np.meshgrid(np.array(rows), np.arange(-p.fit_side, p.fit_side + 1), indexing='ij')
    ii, jj = gi[:, None] + di.ravel()[None, :], gj[:, None] + dj.ravel()[None, :]
    inb = (ii >= 0) & (ii < nx) & (jj >= 0) & (jj < ny)
    ic, jc = np.clip(ii, 0, nx - 1), np.clip(jj, 0, ny - 1)
    w = inb & base[ic, jc]
    x, y, z = xs[ic], ys[jc], np.where(w, med[ic, jc], 0.0)
    first, cnt = _fit_many(x, y, z, w)
    ok = cnt >= 3
    fit, live = first.copy(), ok.copy()
    for _ in range(2):
        k = np.nonzero(live)[0]
        if len(k) == 0:
            break
        r = z[k] - (fit[k, 0, None] * x[k] + fit[k, 1, None] * y[k] + fit[k, 2, None])
        srt = np.sort(np.where(w[k], r, np.inf), axis=1)        # 행별 중앙값(np.nanmedian 보다 훨씬 빠르다)
        c0, row = w[k].sum(1), np.arange(len(k))
        mid = 0.5 * (srt[row, (c0 - 1) // 2] + srt[row, c0 // 2])
        use = w[k] & (np.abs(r - mid[:, None]) <= p.surf_tol / 2)
        again, c2 = _fit_many(x[k], y[k], z[k], use)
        good = c2 >= 3
        fit[k[good]] = again[good]
        fit[k[~good]] = first[k[~good]]
        live[k[~good]] = False
    return fit, ok


def verify_surface(depth, cam: Camera, p: Params, cls, ground, med, xs, ys, floor_z, pts, start, count):
    """[r3] 지면 칸마다 표면 표본으로 가는 광선이 실제로 어디서 끝났는지 확인한다(cls를 제자리에서 바꾼다).

    칸 중앙 높이만 보면, 대부분의 광선이 구멍을 지나 멀리 가고 가장자리의 몇 점만 남은 칸이 바닥으로 보인다."""
    nx, ny = cls.shape
    gi, gj = np.nonzero(ground & np.isin(cls, (GROUND, SLOPE)))
    n = len(gi)
    if n == 0:
        return
    base = ground.copy()                                        # 평면은 판정을 바꾸기 전의 지면으로 맞춘다
    back, has_back = _window_planes(gi, gj, range(-p.fit_back, 0), p, base, med, xs, ys)              # 가까운 쪽
    front, has_front = _window_planes(gi, gj, range(1, p.fit_back + 1), p, base, med, xs, ys)         # 먼 쪽
    flat_plane = np.array([0.0, 0.0, floor_z])
    near_p = np.where(has_back[:, None], back, np.where(has_front[:, None], front, flat_plane))
    far_p = np.where(has_front[:, None], front, near_p)
    planes = np.stack((near_p, far_p), 1)
    m = p.surf_samples
    off = ((np.arange(m) + 0.5) / m - 0.5) * p.cell
    ox, oy = np.meshgrid(off, off, indexing='ij')
    qx = xs[gi][:, None] + ox.ravel()[None, :]
    qy = ys[gj][:, None] + oy.ravel()[None, :]
    qz = planes[:, 0, 0][:, None] * qx + planes[:, 0, 1][:, None] * qy + planes[:, 0, 2][:, None]
    q = np.stack((qx, qy, qz), -1).reshape(-1, 3)
    u, v, zc = cam.project(q)
    ui, vi = np.round(u).astype(np.int64), np.round(v).astype(np.int64)
    in_view = (zc >= p.near_clip) & (zc <= p.far_clip) & (ui >= 0) & (ui < cam.width) & (vi >= 0) & (vi < cam.height)
    meas = np.full(len(q), np.nan)
    meas[in_view] = depth[vi[in_view], ui[in_view]]
    valid = in_view & np.isfinite(meas) & (meas >= p.near_clip) & (meas <= p.far_clip)
    ratio = np.where(valid, meas / np.maximum(zc, 1e-6), 1.0)
    hit = cam.translation + (q - cam.translation) * ratio[:, None]      # 그 광선이 실제로 끝난 점
    hit, valid = hit.reshape(n, m * m, 3), valid.reshape(n, m * m)
    res = [hit[..., 2] - (planes[:, s, 0][:, None] * hit[..., 0] + planes[:, s, 1][:, None] * hit[..., 1] + planes[:, s, 2][:, None])
           for s in (0, 1)]
    below = valid & (res[0] < -p.surf_tol) & (res[1] < -p.surf_tol)
    on = valid & ((np.abs(res[0]) <= p.surf_tol) | (np.abs(res[1]) <= p.surf_tol))
    fb, fo = below.mean(1), on.mean(1)
    # 올라온 것은 광선이 표본보다 앞에서 끝나므로 표본이 아니라 그 칸에 들어온 점으로 본다
    kmap = np.full(nx * ny, -1)
    kmap[gi * ny + gj] = np.arange(n)
    kp = kmap[np.repeat(np.arange(nx * ny), count)]              # pts 는 칸 번호 순으로 정렬돼 있다
    sel = kp >= 0
    k, q_ = kp[sel], pts[sel]
    up_ = np.ones(len(k), bool)
    for s in (0, 1):
        up_ &= q_[:, 2] - (planes[k, s, 0] * q_[:, 0] + planes[k, s, 1] * q_[:, 1] + planes[k, s, 2]) > p.surf_tol
    total = np.bincount(k, minlength=n)
    fa = np.bincount(k, weights=up_, minlength=n) / np.maximum(total, 1)
    new = cls[gi, gj].copy()
    new[fo < p.surf_confirm_frac] = PARTIAL
    new[fa >= p.surf_hit_frac] = RAISED
    new[fb >= p.surf_hit_frac] = SEE_BELOW
    if p.surf_below_points:
        dn = np.ones(len(k), bool)
        for s in (0, 1):
            dn &= q_[:, 2] - (planes[k, s, 0] * q_[:, 0] + planes[k, s, 1] * q_[:, 1] + planes[k, s, 2]) < -p.surf_tol
        fd = np.bincount(k, weights=dn, minlength=n) / np.maximum(total, 1)
        new[fd >= p.surf_hit_frac] = SEE_BELOW
    cls[gi, gj] = new


def near_floor_check(p: Params, count, med, xs, ys, floor_z):
    """[r3] 근거리 바닥이 몸체의 바닥면(z = floor_z, 기울기 0)과 맞는가. 확인할 수 없으면 통과가 아니다."""
    ri = np.nonzero((xs >= p.near_x_min) & (xs <= p.near_x_max))[0]
    cj = np.nonzero(np.abs(ys) <= p.near_y_half)[0]
    sub = np.ix_(ri, cj)
    seen = count[sub] >= p.min_points
    total = seen.size
    out = {'ok': False, 'reason': 'NEAR_FLOOR_UNVERIFIED', 'cell_frac': round(float(seen.mean()), 3) if total else 0.0}
    if total == 0 or seen.sum() < max(6, p.near_min_cell_frac * total):
        return out
    gx, gy = np.meshgrid(xs[ri], ys[cj], indexing='ij')
    x, y, z = gx[seen], gy[seen], med[sub][seen]
    use = np.ones(len(z), bool)
    # 장애물 칸에 끌려가지 않게: 중앙값 근처에서 시작해 잔차가 큰 칸을 빼며 다시 맞춘다
    for _ in range(4):
        a, b, c = _fit(x[use], y[use], z[use])
        r = z - (a * x + b * y + c)
        use = np.abs(r - np.median(r)) <= p.surf_tol
        if use.sum() < max(6, p.near_min_cell_frac * total):
            return out
    a, b, c = _fit(x[use], y[use], z[use])
    angle = math.degrees(math.atan(math.hypot(a, b)))
    offset = a * 0.5 * (p.near_x_min + p.near_x_max) + c - floor_z
    out.update(angle_deg=round(angle, 3), offset_m=round(float(offset), 4), inlier_cells=int(use.sum()))
    if angle > p.near_max_deg or abs(offset) > p.near_max_offset_m:
        out['reason'] = 'NEAR_FLOOR_MISMATCH'
        return out
    out.update(ok=True, reason='OK')
    return out


def shadow_hazards(cost, p: Params, cam: Camera, xs, floor_z):
    """[r3] 각 오차 δ에서 거리 D의 바닥점은 약 (d² + h²)/h·δ 만큼 어긋난다. 위험 칸의 로봇 쪽 그 거리(좌우 1칸 포함)는 FREE → 모름."""
    h = max(float(cam.translation[2]) - floor_z, 0.05)
    delta = math.radians(p.range_unc_deg)
    nx, ny = cost.shape
    li, lj = np.nonzero(cost == LETHAL)
    for i, j in zip(li, lj):
        d = xs[i] - float(cam.translation[0])
        rows = int(math.ceil((d * d + h * h) / h * delta / p.cell))
        seg = cost[max(0, i - rows):i + 1, max(0, j - 1):min(ny, j + 2)]
        seg[seg == FREE] = UNKNOWN


def summarize(r, p: Params, floor_z: float, half_width=0.19):
    """진행 통로(|y| <= half_width)의 요약: 첫 위험까지 거리, 확인된 지면 거리, 계단·경사 해석.

    계단 해석: 지면에서 벗어난 칸들의 거리 구간별 높이가 서로 다른 평평한 단 2개 이상이며 거리에 따라 단조롭게 변하면 STAIRS."""
    xs, ys = cell_centers(p)
    lane = np.abs(ys) <= half_width
    cls = r['cls'][:, lane]
    hazard_rows = np.nonzero(np.isin(cls, HAZARD).sum(1) >= 2)[0]
    first_hazard = None if len(hazard_rows) == 0 else float(xs[hazard_rows[0]] - p.cell / 2)
    ground_rows = np.isin(cls, (GROUND, SLOPE)).mean(1)
    seen_ground = np.nonzero(ground_rows >= 0.6)[0]
    confirmed = None
    if len(seen_ground):
        k = seen_ground[0]
        while k + 1 < len(xs) and ground_rows[k + 1] >= 0.6:
            k += 1
        confirmed = [float(xs[seen_ground[0]] - p.cell / 2), float(xs[k] + p.cell / 2)]
    blind_to = float(xs[seen_ground[0]] - p.cell / 2) if len(seen_ground) else None
    z = r['z'][:, lane]
    off = np.isin(cls, (RAISED, LOWERED, DETACHED))
    rows = []
    for i in range(len(xs)):
        v = z[i][off[i]]
        v = v[np.isfinite(v)]
        if len(v) >= 3 and np.percentile(v, 80) - np.percentile(v, 20) < 0.03:
            rows.append((float(xs[i]), float(np.median(v)) - floor_z))
    levels = []
    for x, h in rows:
        if levels and abs(h - levels[-1][1]) < 0.03:
            levels[-1][2] += 1
            continue
        levels.append([x, h, 1])
    flat = [(x, h) for x, h, n in levels if n >= 2]                    # 두 행 이상 이어지는 평평한 단
    shape = 'NONE'
    if len(flat) >= 2:
        hs = np.array([h for _, h in flat])
        d = np.diff(hs)
        if (d > 0).all() and hs[0] > 0:
            shape = 'STAIRS_UP'
        elif (d < 0).all() and hs[0] < 0:
            shape = 'STAIRS_DOWN'
    if shape == 'NONE' and first_hazard is not None:
        first = np.isin(cls[hazard_rows[0]], HAZARD)
        kinds = cls[hazard_rows[0]][first]
        kind = np.bincount(kinds, minlength=len(NAMES)).argmax()
        shape = {RAISED: 'RAISED', LOWERED: 'LOWERED', SEE_BELOW: 'DROP_SUSPECT', ROUGH: 'ROUGH'}[int(kind)]
    gmask = np.isin(cls, (GROUND, SLOPE)) & np.isfinite(r['slope_long'][:, lane])
    long_ = float(np.median(r['slope_long'][:, lane][gmask])) if gmask.any() else None
    cross = float(np.median(r['slope_cross'][:, lane][gmask])) if gmask.any() else None
    far = None
    if gmask.any():
        gi = np.nonzero(gmask.any(1))[0]
        sel = gmask.copy()
        sel[: gi[max(0, len(gi) // 2)]] = False
        far = (float(np.median(r['slope_long'][:, lane][sel])), float(np.median(r['slope_cross'][:, lane][sel])))
    if first_hazard is not None:
        state = 'HAZARD'
    elif confirmed is None:
        state = 'UNKNOWN'
    elif confirmed[1] < xs[-1] - 0.3:
        state = 'UNKNOWN_BEYOND'
    else:
        state = 'GROUND_AHEAD'                 # 확인된 범위에서 위험을 보지 못함. 주행 허가가 아니다.
    return {'state': state, 'shape': shape, 'first_hazard_x_m': first_hazard, 'ground_x_range_m': confirmed, 'blind_to_x_m': blind_to,
            'slope_long_deg': long_, 'slope_cross_deg': cross, 'far_slope_long_cross_deg': far, 'levels': [(round(x, 3), round(h, 3)) for x, h in flat],
            'slope_reference': 'gravity' if r['gravity_used'] else 'robot_body'}
