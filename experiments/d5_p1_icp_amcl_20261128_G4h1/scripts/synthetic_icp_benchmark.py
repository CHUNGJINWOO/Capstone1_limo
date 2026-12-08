#!/usr/bin/env python3
"""D5 P1: 합성 Ground-Truth 기반 ICP 알고리즘 종합 벤치마크.

검증 시나리오(8종):
  1. straight: 직선 이동 (5 m)
  2. inplace_continuous: 제자리 연속 회전 (2회전)
  3. rot_90_180_360: 90°, 180°, 360° 정밀 회전
  4. alternating_lr: 좌우 방향 반복 회전 (+90°/-90° × 4)
  5. curved: 곡선 주행 (vx=0.20, wz=0.35)
  6. corridor_featureless: 특징점이 부족한 평행 복도 환경 (직선 + 회전)
  7. noise_and_distortion: 센서 가우시안 노이즈(1.5 cm) + YDLIDAR 스캔 왜곡(scan_time=0.10s) + 지연
  8. cumulative_loop: 다중 코너 주행 누적 위치·회전 오차 (ATE, RPE, yaw, 회전 오차율, 연산시간)
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from icp_ablation_experiment import run_odometry_sequence, unwrap_angles, wrap_angle  # noqa: E402


def raycast_segments(x: float, y: float, yaw: float, segments: np.ndarray,
                     angles: np.ndarray, range_min: float = 0.12, range_max: float = 10.0) -> np.ndarray:
    """선분 지도에서 2D LiDAR 거리를 계산한다."""
    world_angles = yaw + angles
    p = segments[:, 0]                          # (M, 2)
    r = segments[:, 1] - segments[:, 0]         # (M, 2)
    d = np.stack((np.cos(world_angles), np.sin(world_angles)), axis=1)  # (K, 2)
    denom = d[:, None, 0] * r[None, :, 1] - d[:, None, 1] * r[None, :, 0]
    qp = p[None, :, :] - np.array([x, y])
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (qp[..., 0] * r[None, :, 1] - qp[..., 1] * r[None, :, 0]) / denom
        u = (qp[..., 0] * d[:, None, 1] - qp[..., 1] * d[:, None, 0]) / denom
    valid = (np.abs(denom) > 1e-9) & (t > range_min) & (u >= 0.0) & (u <= 1.0)
    t_hit = np.where(valid, t, np.inf).min(axis=1)
    t_hit = np.where(t_hit <= range_max, t_hit, np.inf)
    return t_hit


def box_segs(x0: float, y0: float, x1: float, y1: float) -> List[Tuple[Tuple[float, float], Tuple[float, float]]]:
    return [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]


ROOM_SEGMENTS = np.asarray(
    box_segs(-3.0, -2.5, 4.0, 3.0)
    + box_segs(0.8, 0.7, 1.8, 1.6)
    + box_segs(-1.8, -1.5, -0.9, -0.7)
    + [((-3.0, 0.8), (-1.8, 0.8)), ((2.5, -2.5), (2.5, -1.1))],
    dtype=np.float64,
)

CORRIDOR_SEGMENTS = np.asarray(
    [(( -5.0, -0.9), (12.0, -0.9)),
     (( -5.0,  0.9), (12.0,  0.9)),
     (( -5.0, -0.9), (-5.0,  0.9)),
     (( 12.0, -0.9), (12.0,  0.9)),
     ((  3.0,  0.9), ( 3.0,  0.65)),   # 얕은 기둥 1개(거의 특징 없는 복도)
     ((  7.0, -0.9), ( 7.0, -0.65))],
    dtype=np.float64,
)


def simulate_trajectory(steps: List[Tuple[float, float, float]], start: Tuple[float, float, float],
                        segments: np.ndarray, dt: float = 0.1,
                        fov_deg: float = 220.0, n_rays: int = 240,
                        noise_std: float = 0.0, scan_time: float = 0.0,
                        imu_noise_std: float = 0.005, seed: int = 42,
                        laser_x_offset: float = 0.103):
    rng = np.random.default_rng(seed)
    angle_min = -math.radians(fov_deg * 0.5)
    angle_max = math.radians(fov_deg * 0.5)
    angles = np.linspace(angle_min, angle_max, n_rays)
    angle_inc = float(angles[1] - angles[0])
    time_inc = scan_time / max(1, n_rays - 1) if scan_time > 0.0 else 0.0

    x, y, yaw = start
    gt_poses = []
    scans = []
    for vx, wz, dur in steps:
        n_steps = max(1, int(round(dur / dt)))
        for _ in range(n_steps):
            # 스캔 기준 시각 pose
            if scan_time > 0.0:
                ranges = np.empty(n_rays, dtype=np.float64)
                for k in range(n_rays):
                    t_rel = (k - 0.5 * (n_rays - 1)) * time_inc
                    yk = yaw + wz * t_rel
                    xk = x + vx * math.cos(yaw) * t_rel + laser_x_offset * math.cos(yk)
                    yk_pos = y + vx * math.sin(yaw) * t_rel + laser_x_offset * math.sin(yk)
                    ranges[k] = raycast_segments(xk, yk_pos, yk, segments, np.array([angles[k]]))[0]
            else:
                lx = x + laser_x_offset * math.cos(yaw)
                ly = y + laser_x_offset * math.sin(yaw)
                ranges = raycast_segments(lx, ly, yaw, segments, angles)

            if noise_std > 0.0:
                finite = np.isfinite(ranges)
                ranges[finite] = np.maximum(0.15, ranges[finite] + rng.normal(0.0, noise_std, int(np.count_nonzero(finite))))

            gt_poses.append((x, y, yaw))
            scans.append({
                'ranges': ranges,
                'angle_min': angle_min,
                'angle_inc': angle_inc,
                'range_min': 0.12,
                'range_max': 10.0,
                'time_increment': time_inc,
                'scan_time': scan_time,
                'dt': dt,
                'imu_wz': wz + float(rng.normal(0.0, imu_noise_std)),
            })
            # 다음 스텝 진행
            if abs(wz) < 1e-6:
                x += vx * math.cos(yaw) * dt
                y += vx * math.sin(yaw) * dt
            else:
                x += (vx / wz) * (math.sin(yaw + wz * dt) - math.sin(yaw))
                y += (vx / wz) * (-math.cos(yaw + wz * dt) + math.cos(yaw))
                yaw = wrap_angle(yaw + wz * dt)
    return gt_poses, scans


def compute_metrics(gt: List[Tuple[float, float, float]], est: List[Tuple[float, float, float]]) -> Dict[str, Any]:
    # 기준 원점 정렬(첫 프레임)
    gx0, gy0, gyaw0 = gt[0]
    c0, s0 = math.cos(-gyaw0), math.sin(-gyaw0)
    gt_loc = []
    for gx, gy, gyaw in gt:
        dx, dy = gx - gx0, gy - gy0
        gt_loc.append((c0 * dx - s0 * dy, s0 * dx + c0 * dy, wrap_angle(gyaw - gyaw0)))

    pos_errs = [math.hypot(e[0] - g[0], e[1] - g[1]) for g, e in zip(gt_loc, est)]
    yaw_errs = [abs(wrap_angle(e[2] - g[2])) for g, e in zip(gt_loc, est)]

    gt_u = unwrap_angles([g[2] for g in gt_loc])
    est_u = unwrap_angles([e[2] for e in est])
    gt_abs_rot = float(np.sum(np.abs(np.diff(gt_u))))
    est_abs_rot = float(np.sum(np.abs(np.diff(est_u))))
    net_gt_rot = float(gt_u[-1] - gt_u[0])
    net_est_rot = float(est_u[-1] - est_u[0])

    # RPE (10 스캔 = 1.0 s 간격)
    rpe_t, rpe_r = [], []
    step = 10
    for i in range(len(gt_loc) - step):
        dg_x = gt_loc[i + step][0] - gt_loc[i][0]
        dg_y = gt_loc[i + step][1] - gt_loc[i][1]
        de_x = est[i + step][0] - est[i][0]
        de_y = est[i + step][1] - est[i][1]
        rpe_t.append(abs(math.hypot(de_x, de_y) - math.hypot(dg_x, dg_y)))
        dg_r = wrap_angle(gt_loc[i + step][2] - gt_loc[i][2])
        de_r = wrap_angle(est[i + step][2] - est[i][2])
        rpe_r.append(abs(wrap_angle(de_r - dg_r)))

    rot_err_pct = None
    if abs(net_gt_rot) > 0.3:
        rot_err_pct = round(100.0 * (net_est_rot - net_gt_rot) / net_gt_rot, 2)
    abs_rot_err_pct = round(100.0 * (est_abs_rot - gt_abs_rot) / gt_abs_rot, 2) if gt_abs_rot > 0.3 else None

    return {
        'ate_rmse_m': round(float(np.sqrt(np.mean(np.square(pos_errs)))), 4),
        'ate_max_m': round(float(np.max(pos_errs)), 4),
        'yaw_rmse_deg': round(math.degrees(float(np.sqrt(np.mean(np.square(yaw_errs))))), 3),
        'yaw_final_err_deg': round(math.degrees(wrap_angle(est[-1][2] - gt_loc[-1][2])), 3),
        'rpe_trans_rmse_m': round(float(np.sqrt(np.mean(np.square(rpe_t)))), 4) if rpe_t else 0.0,
        'rpe_rot_rmse_deg': round(math.degrees(float(np.sqrt(np.mean(np.square(rpe_r))))), 3) if rpe_r else 0.0,
        'net_rot_err_pct': rot_err_pct,
        'abs_rot_err_pct': abs_rot_err_pct,
    }


def main():
    out_dir = Path(sys.argv[1])
    out_dir.mkdir(parents=True, exist_ok=True)

    scenarios = {
        '1_straight': simulate_trajectory([(0.20, 0.0, 12.0)], (-1.0, 0.0, 0.0), ROOM_SEGMENTS),
        '2_inplace_2turns': simulate_trajectory([(0.0, 0.45, 2 * 2 * math.pi / 0.45)], (0.0, 0.0, 0.0), ROOM_SEGMENTS),
        '3_rot_90_180_360': simulate_trajectory([
            (0.0, 0.4, (math.pi / 2) / 0.4), (0.0, 0.0, 0.5),
            (0.0, 0.4, math.pi / 0.4), (0.0, 0.0, 0.5),
            (0.0, 0.4, (2 * math.pi) / 0.4),
        ], (0.0, 0.0, 0.0), ROOM_SEGMENTS),
        '4_alternating_lr': simulate_trajectory(
            [(0.0, 0.4, (math.pi / 2) / 0.4), (0.0, -0.4, (math.pi / 2) / 0.4)] * 4,
            (0.0, 0.0, 0.0), ROOM_SEGMENTS,
        ),
        '5_curved': simulate_trajectory([(0.20, 0.35, 10.0), (0.20, -0.30, 8.0)], (-1.5, -0.5, 0.2), ROOM_SEGMENTS),
        '6_corridor_featureless': simulate_trajectory(
            [(0.22, 0.0, 12.0), (0.0, 0.4, math.pi / 0.4), (0.22, 0.0, 8.0)],
            (-2.0, 0.0, 0.0), CORRIDOR_SEGMENTS,
        ),
        '7_noise_distortion_100ms': simulate_trajectory(
            [(0.0, 0.5, (2 * math.pi) / 0.5), (0.18, 0.35, 6.0)],
            (0.0, 0.0, 0.0), ROOM_SEGMENTS, noise_std=0.015, scan_time=0.10,
        ),
        '8_cumulative_loop': simulate_trajectory(
            [(0.20, 0.0, 8.0), (0.0, 0.45, (math.pi / 2) / 0.45),
             (0.20, 0.0, 6.0), (0.0, 0.45, (math.pi / 2) / 0.45),
             (0.20, 0.0, 8.0), (0.0, 0.45, (math.pi / 2) / 0.45),
             (0.20, 0.0, 6.0), (0.0, 0.45, (math.pi / 2) / 0.45)],
            (-2.0, -1.8, 0.0), ROOM_SEGMENTS, noise_std=0.008, scan_time=0.098,
        ),
    }

    variants = ['V0_baseline_f4', 'V1_kf030_notrim', 'V3_plicp', 'V4_plicp_imu_prior_deskew']
    results: Dict[str, Any] = {}
    for sname, (gt, scans) in scenarios.items():
        results[sname] = {}
        for var in variants:
            res = run_odometry_sequence(scans, var)
            m = compute_metrics(gt, res['poses'])
            m['compute_ms_p50'] = round(res['compute_ms_p50'], 2)
            m['compute_ms_p95'] = round(res['compute_ms_p95'], 2)
            results[sname][var] = m

    (out_dir / 'synthetic_benchmark.json').write_text(json.dumps(results, indent=2, ensure_ascii=False))
    print(json.dumps(results, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
