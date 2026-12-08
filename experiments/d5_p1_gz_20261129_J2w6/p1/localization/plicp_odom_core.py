#!/usr/bin/env python3
"""D5 P1 독립 후보 모듈: 2D Point-to-Line ICP (PLICP) + IMU Prior 주행계 코어.

===========================================================================
[학습/설계 주석] 왜 기존 F4 Point-to-Point ICP에서 ~7~13% 회전 과소 추정이 발생했는가?
---------------------------------------------------------------------------
1. 이산 빔 간격(discrete beam quantization)과 접선 인력(tangential pull):
   - LIMO 2D LiDAR는 유한한 각도 해상도(Gazebo ~0.33 deg, 실차 ~0.9 deg)로 직선 벽을 샘플링한다.
   - 회전 시 현재 스캔의 빔 i는 키프레임의 정확히 같은 벽 지점이 아니라 가장 가까운 이전 빔 j와 매칭된다.
   - Point-to-Point(P2P) SVD는 법선 성분뿐 아니라 벽면 접선(tangential) 성분 거리도 함께 줄이려 하므로,
     스캔 전체에 회전을 되돌리는 방향의 복원 토크가 생겨 약 1.3~3.7%의 구조적 회전 과소 추정이 남는다.
2. 원거리 코너 편향 85% Trimming + 잦은 키프레임 리셋(0.12 rad) + 반복 상한(18회):
   - P2P 잔차는 벽 접선 방향에서 r * dtheta로 거리에 비례해 커진다.
   - 기존 F4의 `np.percentile(..., 85.0)`은 원거리 특징점(회전 레버암 r이 큰 벽 끝·코너)을 이상치로
     우선 제거하고, `kf=0.12 rad`마다 T_kfc=I로 초기화하며, 18회 안에 미수렴해 오차가 -7~-13%로 증폭된다.
3. Point-to-Line(PLICP) + Huber 강건 가중치 + 퇴화 감지:
   - 잔차를 r_i = n_i^T (R p_i + t - q_i)로 두면 벽면 접선 미끄럼을 허용하므로
     직선 벽에서 회전 과소 바이어스가 사라지고 2~5회 반복 만에 0.1% 이내로 수렴한다.
   - 거리 기반 85% 절단 대신 잔차 크기 기반 Huber 가중치를 사용해 원거리 코너의 회전 지렛대를 보존한다.
   - 평행 복도처럼 H = J^T W J의 최소 고유값이 작은 퇴화 상황은 고유값으로 검출해 공분산을 상향한다.

주의: 이 모듈은 D5 P1 독립 연구 후보이며, 기존 `capstone_ws`나 Claude의 SECWD 트리를 직접 수정하지 않는다.
===========================================================================
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Any, Dict, Optional, Tuple

import numpy as np


def wrap_angle(angle: float) -> float:
    """각도를 [-pi, pi] 범위로 정규화한다."""
    return math.atan2(math.sin(angle), math.cos(angle))


def se2_to_mat(x: float, y: float, yaw: float) -> np.ndarray:
    """SE(2) (x, y, yaw)를 3x3 동차 변환 행렬로 변환한다."""
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, x], [s, c, y], [0.0, 0.0, 1.0]], dtype=np.float64)


def mat_to_se2(T: np.ndarray) -> Tuple[float, float, float]:
    """3x3 SE(2) 동차 행렬에서 (x, y, yaw)를 추출한다."""
    return float(T[0, 2]), float(T[1, 2]), math.atan2(float(T[1, 0]), float(T[0, 0]))


@dataclass(frozen=True)
class PlIcpConfig:
    """PLICP 주행계 설정값.

    왜 기본 `enable_deskew=False`인가:
      합성·이상 환경에서는 +wz 보정이 유효했으나, 실차 `ydlidar_ros2_driver`(`inverted: true`)
      단일 강회전 구간에서 부호·속도 결합 민감도가 관측되어 하드웨어 스윕 방향 검증 전까지는
      `enable_imu_prior=True, enable_deskew=False`를 보수적 기본값으로 둔다.
    """

    laser_x_offset: float = 0.103
    min_range: float = 0.15
    max_range: float = 9.5
    max_icp_iterations: int = 25
    max_correspondence_dist: float = 0.35
    huber_delta: float = 0.08
    step_tol: float = 1e-5
    keyframe_trans_thresh: float = 0.30
    keyframe_rot_thresh: float = 0.30
    min_inliers: int = 12
    min_normal_inliers: int = 12
    max_neighbor_beam_gap: int = 3
    max_neighbor_dist: float = 0.25
    degenerate_eig_thresh: float = 3.0
    enable_imu_prior: bool = True
    enable_deskew: bool = False
    deskew_sign: float = 1.0
    max_dt_sec: float = 0.5


@dataclass(frozen=True)
class PlIcpStepResult:
    """단일 스캔 처리 결과(기존 `/odometry/lidar_odom` 및 `/diagnostics/f4_latency` 계약 대응)."""

    stamp_sec: float
    x: float
    y: float
    yaw: float
    vx: float
    vy: float
    wz: float
    cov_x: float
    cov_y: float
    cov_yaw: float
    compute_ms: float
    inliers: int
    iters: int
    mean_err_m: float
    degenerate: bool
    kf_reset: bool


def scan_to_base_points(
    ranges: np.ndarray,
    angle_min: float,
    angle_inc: float,
    range_min: float,
    range_max: float,
    cfg: PlIcpConfig,
    time_increment: float = 0.0,
    scan_time: float = 0.0,
    deskew_wz: float = 0.0,
    deskew_vx: float = 0.0,
) -> Tuple[np.ndarray, np.ndarray]:
    """2D LaserScan을 `base_footprint` 기준 직교좌표 점군과 원본 빔 인덱스로 변환한다."""
    r = np.asarray(ranges, dtype=np.float64)
    n = len(r)
    if n == 0:
        return np.empty((0, 2), dtype=np.float64), np.empty(0, dtype=np.int64)

    idx = np.arange(n, dtype=np.float64)
    angles = angle_min + idx * angle_inc
    lo = max(cfg.min_range, float(range_min))
    hi = min(cfg.max_range, float(range_max))
    valid = np.isfinite(r) & (r >= lo) & (r <= hi)
    r_v = r[valid]
    a_v = angles[valid]
    i_v = idx[valid]
    if len(r_v) < cfg.min_inliers:
        return np.empty((0, 2), dtype=np.float64), np.empty(0, dtype=np.int64)

    lx = r_v * np.cos(a_v) + cfg.laser_x_offset
    ly = r_v * np.sin(a_v)

    if cfg.enable_deskew and (abs(deskew_wz) > 1e-6 or abs(deskew_vx) > 1e-6):
        dt_inc = time_increment if time_increment > 0.0 else (scan_time / max(1, n - 1) if scan_time > 0.0 else 0.0)
        if dt_inc > 0.0:
            t_rel = cfg.deskew_sign * (i_v - 0.5 * (n - 1)) * dt_inc
            dth = deskew_wz * t_rel
            c = np.cos(dth)
            s = np.sin(dth)
            px = c * lx - s * ly + deskew_vx * t_rel
            py = s * lx + c * ly
            return np.column_stack((px, py)), i_v.astype(np.int64)

    return np.column_stack((lx, ly)), i_v.astype(np.int64)


def compute_scan_normals(
    pts: np.ndarray,
    beam_idx: np.ndarray,
    max_beam_gap: int = 3,
    max_neighbor_dist: float = 0.25,
) -> Tuple[np.ndarray, np.ndarray]:
    """연속된 빔 5점(우선) 및 3점(폴백) 차분으로 노이즈가 완화된 2D 단위 법선 벡터를 생성한다."""
    m = len(pts)
    normals = np.zeros((m, 2), dtype=np.float64)
    valid = np.zeros(m, dtype=bool)
    if m < 5:
        return normals, valid

    # 1차: 3점(1-hop) 폴백 마스크
    gap1 = (beam_idx[1:-1] - beam_idx[:-2] <= max_beam_gap) & (
        beam_idx[2:] - beam_idx[1:-1] <= max_beam_gap
    )
    d1_prev = np.linalg.norm(pts[1:-1] - pts[:-2], axis=1)
    d1_next = np.linalg.norm(pts[2:] - pts[1:-1], axis=1)
    dist1 = (d1_prev <= max_neighbor_dist) & (d1_next <= max_neighbor_dist)
    tang1 = pts[2:] - pts[:-2]
    tn1 = np.hypot(tang1[:, 0], tang1[:, 1])
    ok1 = gap1 & dist1 & (tn1 >= 1e-4)

    n_inner = np.zeros((m - 2, 2), dtype=np.float64)
    n_inner[ok1, 0] = -tang1[ok1, 1] / tn1[ok1]
    n_inner[ok1, 1] = tang1[ok1, 0] / tn1[ok1]
    normals[1:-1] = n_inner
    valid[1:-1] = ok1

    # 2차: 5점(2-hop) 평활 법선으로 덮어쓰기(4mm 거리 노이즈에 의한 가짜 종방향 법선 성분 억제)
    gap2 = (beam_idx[2:-2] - beam_idx[:-4] <= max_beam_gap * 2) & (
        beam_idx[4:] - beam_idx[2:-2] <= max_beam_gap * 2
    )
    d2_prev = np.linalg.norm(pts[2:-2] - pts[:-4], axis=1)
    d2_next = np.linalg.norm(pts[4:] - pts[2:-2], axis=1)
    dist2 = (d2_prev <= max_neighbor_dist * 2.0) & (d2_next <= max_neighbor_dist * 2.0)
    tang2 = pts[4:] - pts[:-4]
    tn2 = np.hypot(tang2[:, 0], tang2[:, 1])
    ok2 = gap2 & dist2 & (tn2 >= 1e-4)

    n2_inner = np.zeros((m - 4, 2), dtype=np.float64)
    n2_inner[ok2, 0] = -tang2[ok2, 1] / tn2[ok2]
    n2_inner[ok2, 1] = tang2[ok2, 0] / tn2[ok2]
    normals[2:-2][ok2] = n2_inner[ok2]
    valid[2:-2] |= ok2
    return normals, valid


def _icp_p2p_fallback(
    src_pts: np.ndarray,
    dst_pts: np.ndarray,
    init_T: np.ndarray,
    max_iter: int = 15,
    max_dist: float = 0.35,
    step_tol: float = 1e-5,
) -> Tuple[np.ndarray, Dict[str, Any]]:
    """법선 점이 부족할 때만 Trimming 없이 사용하는 P2P SVD 폴백."""
    T = init_T.copy()
    max_d2 = max_dist * max_dist
    inliers_cnt = 0
    iters_used = 0
    mean_err = 0.0

    for it in range(max_iter):
        iters_used = it + 1
        transformed = (src_pts @ T[:2, :2].T) + T[:2, 2]
        diff = transformed[:, None, :] - dst_pts[None, :, :]
        dist2 = np.sum(diff * diff, axis=2)
        nn_idx = np.argmin(dist2, axis=1)
        min_d2 = dist2[np.arange(len(src_pts)), nn_idx]

        mask = min_d2 < max_d2
        inliers_cnt = int(np.count_nonzero(mask))
        if inliers_cnt < 10:
            break

        p = transformed[mask]
        q = dst_pts[nn_idx[mask]]
        mean_err = float(np.sqrt(np.mean(min_d2[mask])))

        p_mean = np.mean(p, axis=0)
        q_mean = np.mean(q, axis=0)
        H = (p - p_mean).T @ (q - q_mean)
        U, _, Vt = np.linalg.svd(H)
        R_delta = Vt.T @ U.T
        if np.linalg.det(R_delta) < 0:
            Vt[1, :] *= -1
            R_delta = Vt.T @ U.T
        t_delta = q_mean - (R_delta @ p_mean)

        T_delta = np.eye(3, dtype=np.float64)
        T_delta[:2, :2] = R_delta
        T_delta[:2, 2] = t_delta
        T = T_delta @ T

        if math.hypot(t_delta[0], t_delta[1]) + abs(math.atan2(R_delta[1, 0], R_delta[0, 0])) < step_tol:
            break

    return T, {
        'inliers': inliers_cnt,
        'iters': iters_used,
        'mean_err': mean_err,
        'degenerate': True,
        'min_eig_trans': 0.0,
        'cov_diag': (0.05, 0.05, 0.02),
    }


def solve_plicp(
    src_pts: np.ndarray,
    dst_pts: np.ndarray,
    dst_normals: np.ndarray,
    dst_nvalid: np.ndarray,
    init_T: np.ndarray,
    cfg: PlIcpConfig,
) -> Tuple[np.ndarray, Dict[str, Any]]:
    """Huber 가중 2D Point-to-Line ICP를 수행하고 Hessian 퇴화 여부를 함께 반환한다."""
    T = init_T.copy()
    max_d2 = cfg.max_correspondence_dist * cfg.max_correspondence_dist
    inlier_cnt = 0
    iters_used = 0
    mean_err = 0.0
    last_H_trans = np.zeros((2, 2), dtype=np.float64)
    last_H_yaw = 0.0
    degenerate = False

    for it in range(cfg.max_icp_iterations):
        iters_used = it + 1
        transformed = (src_pts @ T[:2, :2].T) + T[:2, 2]
        diff = transformed[:, None, :] - dst_pts[None, :, :]
        dist2 = np.sum(diff * diff, axis=2)
        nn_idx = np.argmin(dist2, axis=1)
        min_d2 = dist2[np.arange(len(src_pts)), nn_idx]

        inlier_mask = min_d2 < max_d2
        inlier_cnt = int(np.count_nonzero(inlier_mask))
        normal_mask = inlier_mask & dst_nvalid[nn_idx]

        if np.count_nonzero(normal_mask) < cfg.min_normal_inliers:
            if inlier_cnt < cfg.min_inliers:
                degenerate = True
                break
            return _icp_p2p_fallback(
                src_pts, dst_pts, T, max_iter=15, max_dist=cfg.max_correspondence_dist, step_tol=cfg.step_tol
            )

        p = transformed[normal_mask]
        q = dst_pts[nn_idx[normal_mask]]
        n = dst_normals[nn_idx[normal_mask]]

        r = np.sum(n * (p - q), axis=1)
        abs_r = np.abs(r)
        w = np.where(abs_r <= cfg.huber_delta, 1.0, cfg.huber_delta / np.maximum(abs_r, 1e-9))
        mean_err = float(np.mean(abs_r))

        j_theta = -p[:, 1] * n[:, 0] + p[:, 0] * n[:, 1]
        J = np.column_stack((n[:, 0], n[:, 1], j_theta))
        JW = J * w[:, None]
        H = JW.T @ J
        b = -(JW.T @ r)
        last_H_trans = H[:2, :2]
        last_H_yaw = float(H[2, 2])

        H_reg = H + np.diag([1e-3, 1e-3, 1e-4])
        try:
            dx = np.linalg.solve(H_reg, b)
        except np.linalg.LinAlgError:
            degenerate = True
            break

        step_trans = math.hypot(dx[0], dx[1])
        step_rot = abs(dx[2])
        if step_trans > 0.25:
            scale = 0.25 / step_trans
            dx[0] *= scale
            dx[1] *= scale
        if step_rot > 0.35:
            dx[2] *= 0.35 / step_rot

        T = se2_to_mat(float(dx[0]), float(dx[1]), float(dx[2])) @ T
        if step_trans + step_rot < cfg.step_tol:
            break

    # 병진 Hessian(2x2) 고유값으로 평행 복도 같은 종방향 퇴화 검출
    eigs = np.linalg.eigvalsh(last_H_trans) if np.any(last_H_trans) else np.array([0.0, 0.0])
    min_eig_trans = float(max(0.0, eigs[0]))
    if min_eig_trans < cfg.degenerate_eig_thresh or last_H_yaw < 1.0:
        degenerate = True

    # 퇴화 축 공분산을 동적으로 상향해 F5 EKF/AMCL이 거짓 고정밀값(0.004)을 과신하지 않도록 함
    sigma2 = max(1e-4, mean_err * mean_err + 0.0004)
    if degenerate:
        cov_x, cov_y = 0.08, 0.08
    else:
        cov_x = float(np.clip(sigma2 / max(eigs[0], 1e-2) + 0.002, 0.002, 0.05))
        cov_y = float(np.clip(sigma2 / max(eigs[0], 1e-2) + 0.002, 0.002, 0.05))
    cov_yaw = float(np.clip(sigma2 / max(last_H_yaw, 1e-2) + 0.001, 0.001, 0.03))

    return T, {
        'inliers': inlier_cnt,
        'iters': iters_used,
        'mean_err': mean_err,
        'degenerate': degenerate,
        'min_eig_trans': min_eig_trans,
        'cov_diag': (cov_x, cov_y, cov_yaw),
    }


class PlIcpOdometryEstimator:
    """상태를 유지하는 PLICP 키프레임 오도메트리 추정기."""

    def __init__(self, cfg: Optional[PlIcpConfig] = None) -> None:
        self.cfg = cfg or PlIcpConfig()
        self._kf_pts: Optional[np.ndarray] = None
        self._kf_normals: Optional[np.ndarray] = None
        self._kf_nvalid: Optional[np.ndarray] = None
        self._T_okf = np.eye(3, dtype=np.float64)
        self._T_kfc = np.eye(3, dtype=np.float64)
        self._prev_stamp: Optional[float] = None
        self._prev_pose = (0.0, 0.0, 0.0)
        self._prev_step = np.eye(3, dtype=np.float64)

    def reset(self) -> None:
        """내부 키프레임 및 누적 자세를 초기화한다."""
        self._kf_pts = None
        self._kf_normals = None
        self._kf_nvalid = None
        self._T_okf = np.eye(3, dtype=np.float64)
        self._T_kfc = np.eye(3, dtype=np.float64)
        self._prev_stamp = None
        self._prev_pose = (0.0, 0.0, 0.0)
        self._prev_step = np.eye(3, dtype=np.float64)

    def step(
        self,
        ranges: np.ndarray,
        stamp_sec: float,
        angle_min: float,
        angle_inc: float,
        range_min: float,
        range_max: float,
        imu_wz: float = 0.0,
        odom_vx: float = 0.0,
        time_increment: float = 0.0,
        scan_time: float = 0.0,
    ) -> Optional[PlIcpStepResult]:
        """단일 LaserScan을 정합해 최신 자세·속도·공분산·진단값을 반환한다."""
        t0 = time.perf_counter()
        dt = (stamp_sec - self._prev_stamp) if self._prev_stamp is not None else 0.0
        self._prev_stamp = stamp_sec

        pts, bidx = scan_to_base_points(
            ranges,
            angle_min,
            angle_inc,
            range_min,
            range_max,
            self.cfg,
            time_increment=time_increment,
            scan_time=scan_time,
            deskew_wz=imu_wz,
            deskew_vx=odom_vx,
        )
        if len(pts) < self.cfg.min_inliers:
            return None

        if self._kf_pts is None:
            self._kf_pts = pts
            self._kf_normals, self._kf_nvalid = compute_scan_normals(
                pts, bidx, self.cfg.max_neighbor_beam_gap, self.cfg.max_neighbor_dist
            )
            self._prev_pose = (0.0, 0.0, 0.0)
            ms = (time.perf_counter() - t0) * 1000.0
            return PlIcpStepResult(
                stamp_sec=stamp_sec,
                x=0.0,
                y=0.0,
                yaw=0.0,
                vx=0.0,
                vy=0.0,
                wz=0.0,
                cov_x=0.002,
                cov_y=0.002,
                cov_yaw=0.001,
                compute_ms=ms,
                inliers=len(pts),
                iters=0,
                mean_err_m=0.0,
                degenerate=False,
                kf_reset=True,
            )

        if self.cfg.enable_imu_prior and 0.002 < dt < self.cfg.max_dt_sec:
            self._T_kfc = self._T_kfc @ se2_to_mat(0.0, 0.0, imu_wz * dt)
        elif not self.cfg.enable_imu_prior:
            self._T_kfc = self._T_kfc @ self._prev_step

        assert self._kf_normals is not None and self._kf_nvalid is not None
        T_refined, info = solve_plicp(
            pts, self._kf_pts, self._kf_normals, self._kf_nvalid, self._T_kfc, self.cfg
        )

        # 정합 인라이어 부족 시 발산을 막고 IMU prior만 반영한 자세를 유지한다.
        if info['inliers'] < self.cfg.min_inliers:
            T_oc = self._T_okf @ self._T_kfc
        else:
            self._T_kfc = T_refined
            T_oc = self._T_okf @ self._T_kfc

        x, y, yaw = mat_to_se2(T_oc)
        px, py, pyaw = self._prev_pose
        self._prev_pose = (x, y, yaw)
        self._prev_step = np.linalg.inv(se2_to_mat(px, py, pyaw)) @ T_oc

        vx = vy = wz = 0.0
        if 0.002 < dt < self.cfg.max_dt_sec:
            # base_footprint 프레임 기준 선속도·각속도 계산
            dx_w = x - px
            dy_w = y - py
            c, s = math.cos(yaw), math.sin(yaw)
            vx = (c * dx_w + s * dy_w) / dt
            vy = (-s * dx_w + c * dy_w) / dt
            wz = wrap_angle(yaw - pyaw) / dt

        dx_kf, dy_kf, dyaw_kf = mat_to_se2(self._T_kfc)
        kf_reset = False
        if (
            math.hypot(dx_kf, dy_kf) >= self.cfg.keyframe_trans_thresh
            or abs(dyaw_kf) >= self.cfg.keyframe_rot_thresh
        ):
            self._kf_pts = pts
            self._kf_normals, self._kf_nvalid = compute_scan_normals(
                pts, bidx, self.cfg.max_neighbor_beam_gap, self.cfg.max_neighbor_dist
            )
            self._T_okf = T_oc.copy()
            self._T_kfc = np.eye(3, dtype=np.float64)
            kf_reset = True

        cov_x, cov_y, cov_yaw = info['cov_diag']
        ms = (time.perf_counter() - t0) * 1000.0
        return PlIcpStepResult(
            stamp_sec=stamp_sec,
            x=x,
            y=y,
            yaw=yaw,
            vx=vx,
            vy=vy,
            wz=wz,
            cov_x=cov_x,
            cov_y=cov_y,
            cov_yaw=cov_yaw,
            compute_ms=ms,
            inliers=int(info['inliers']),
            iters=int(info['iters']),
            mean_err_m=float(info['mean_err']),
            degenerate=bool(info['degenerate']),
            kf_reset=kf_reset,
        )
