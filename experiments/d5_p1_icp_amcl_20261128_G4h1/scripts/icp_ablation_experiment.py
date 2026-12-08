#!/usr/bin/env python3
"""D5 P1: 기존 Gazebo(d1_rot_open, d1_rot_spawnA1) 및 실차 LIMO rosbag 대상
ICP 회전 과소 추정 원인 분해 및 알고리즘(Point-to-Point vs Point-to-Line + IMU prior + deskew) 비교 실험.

기존 capstone_ws 소스를 수정하지 않고, 동일 알고리즘(V0)과 개선 후보(V1~V4)를
동일 입력 스캔에 적용해 회전 오차율(%), 처리 시간(ms), 잔차 특성을 정량 비교한다.
"""
from __future__ import annotations

import json
import math
import sqlite3
import sys
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def unwrap_angles(seq: List[float]) -> np.ndarray:
    if not seq:
        return np.zeros(0, dtype=np.float64)
    out = [0.0]
    for i in range(1, len(seq)):
        out.append(out[-1] + wrap_angle(seq[i] - seq[i - 1]))
    return np.asarray(out, dtype=np.float64)


def mat_to_se2(T: np.ndarray) -> Tuple[float, float, float]:
    return float(T[0, 2]), float(T[1, 2]), math.atan2(float(T[1, 0]), float(T[0, 0]))


def se2_to_mat(x: float, y: float, yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, x], [s, c, y], [0.0, 0.0, 1.0]], dtype=np.float64)


def scan_to_points(ranges: np.ndarray, angle_min: float, angle_inc: float,
                   range_min: float, range_max: float, laser_x_offset: float = 0.103,
                   time_increment: float = 0.0, scan_time: float = 0.0,
                   deskew_wz: float = 0.0, deskew_vx: float = 0.0) -> Tuple[np.ndarray, np.ndarray]:
    """LaserScan을 base_footprint 평면 점군으로 변환한다(선택적 intra-scan motion deskew 지원).

    왜 필요한가:
      실차 YDLIDAR는 1회 스캔 동안 약 0.10 s에 걸쳐 빔을 순차 측정한다.
      회전 각속도 wz로 회전 중이면 스캔 끝부분 빔은 시작점 대비 wz * t_beam만큼 회전된 자세에서
      측정되므로, 이를 스캔 기준 시각으로 역보정(deskew)해야 스캔 왜곡이 제거된다.
    """
    r = np.asarray(ranges, dtype=np.float64)
    n = len(r)
    idx = np.arange(n, dtype=np.float64)
    angles = angle_min + idx * angle_inc
    valid = np.isfinite(r) & (r >= max(0.15, range_min)) & (r <= min(9.5, range_max))
    r_v = r[valid]
    a_v = angles[valid]
    i_v = idx[valid]
    if len(r_v) < 20:
        return np.empty((0, 2), dtype=np.float64), np.empty(0, dtype=np.int64)

    if abs(deskew_wz) > 1e-6 or abs(deskew_vx) > 1e-6:
        dt_inc = time_increment if time_increment > 0.0 else (scan_time / max(1, n - 1) if scan_time > 0.0 else 0.0)
        if dt_inc > 0.0:
            # 스캔 중간 시각 기준으로 보정(평균 스탬프 오프셋 최소화)
            t_rel = (i_v - 0.5 * (n - 1)) * dt_inc
            dth = deskew_wz * t_rel
            lx = r_v * np.cos(a_v) + laser_x_offset
            ly = r_v * np.sin(a_v)
            c = np.cos(dth)
            s = np.sin(dth)
            px = c * lx - s * ly + deskew_vx * t_rel
            py = s * lx + c * ly
            return np.column_stack((px, py)), i_v.astype(np.int64)

    px = r_v * np.cos(a_v) + laser_x_offset
    py = r_v * np.sin(a_v)
    return np.column_stack((px, py)), i_v.astype(np.int64)


def compute_scan_normals(pts: np.ndarray, beam_idx: np.ndarray, max_neighbor_dist: float = 0.25) -> Tuple[np.ndarray, np.ndarray]:
    """인접 빔 점으로부터 2D 국부 법선 벡터와 유효 마스크를 계산한다(Point-to-Line ICP용)."""
    m = len(pts)
    normals = np.zeros((m, 2), dtype=np.float64)
    valid = np.zeros(m, dtype=bool)
    if m < 5:
        return normals, valid

    for i in range(1, m - 1):
        # 점프 엣지(물체 경계/폐색)에서는 법선 추정을 건너뛴다
        if beam_idx[i] - beam_idx[i - 1] > 3 or beam_idx[i + 1] - beam_idx[i] > 3:
            continue
        d_prev = np.linalg.norm(pts[i] - pts[i - 1])
        d_next = np.linalg.norm(pts[i + 1] - pts[i])
        if d_prev > max_neighbor_dist or d_next > max_neighbor_dist:
            continue
        tang = pts[i + 1] - pts[i - 1]
        tn = float(np.hypot(tang[0], tang[1]))
        if tn < 1e-4:
            continue
        # 2D 법선(원점 방향 지향 여부와 무관하게 단위 법선)
        normals[i, 0] = -tang[1] / tn
        normals[i, 1] = tang[0] / tn
        valid[i] = True
    return normals, valid


def icp_p2p(src_pts: np.ndarray, dst_pts: np.ndarray, init_T: np.ndarray,
            max_iter: int = 18, max_dist: float = 0.30, trim_pct: float = 85.0,
            step_tol: float = 1e-4) -> Tuple[np.ndarray, Dict[str, Any]]:
    """기존 F4 노드와 동일한 Point-to-Point Trimmed SVD ICP."""
    T = init_T.copy()
    max_d2 = max_dist * max_dist
    inlier_cnt = 0
    iters_used = 0
    hit_max_iter = False
    mean_d2 = 0.0

    for it in range(max_iter):
        iters_used = it + 1
        R = T[:2, :2]
        t = T[:2, 2]
        transformed = (src_pts @ R.T) + t
        diff = transformed[:, None, :] - dst_pts[None, :, :]
        dist2 = np.sum(diff * diff, axis=2)
        nn_idx = np.argmin(dist2, axis=1)
        min_d2 = dist2[np.arange(len(src_pts)), nn_idx]

        inliers = min_d2 < max_d2
        inlier_cnt = int(np.count_nonzero(inliers))
        if inlier_cnt < 12:
            break

        inlier_indices = np.where(inliers)[0]
        inlier_d2 = min_d2[inlier_indices]
        if trim_pct < 100.0:
            cutoff = np.percentile(inlier_d2, trim_pct)
            keep = inlier_indices[inlier_d2 <= cutoff]
            if len(keep) < 10:
                keep = inlier_indices
        else:
            keep = inlier_indices

        p = transformed[keep]
        q = dst_pts[nn_idx[keep]]
        mean_d2 = float(np.mean(min_d2[keep]))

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

        step_norm = math.hypot(t_delta[0], t_delta[1]) + abs(math.atan2(R_delta[1, 0], R_delta[0, 0]))
        if step_norm < step_tol:
            break
    else:
        hit_max_iter = True

    return T, {'inliers': inlier_cnt, 'iters': iters_used, 'hit_max_iter': hit_max_iter, 'mean_d2': mean_d2}


def icp_plicp(src_pts: np.ndarray, dst_pts: np.ndarray, dst_normals: np.ndarray, dst_nvalid: np.ndarray,
              init_T: np.ndarray, max_iter: int = 25, max_dist: float = 0.35,
              huber_delta: float = 0.08, step_tol: float = 1e-5) -> Tuple[np.ndarray, Dict[str, Any]]:
    """2D Point-to-Line ICP (Gauss-Newton + Huber 강건 가중치 + 퇴화 고유값 감쇠).

    왜 회전 과소 추정을 해결하는가:
      직선 벽을 따라 이산 빔 간격 때문에 Point-to-Point는 접선 방향 끌어당김(회전 과소 바이어스)을
      유발한다. Point-to-Line은 법선 방향 오차 n^T (R p + t - q)만 최소화하므로
      접선 미끄럼 자유도를 허용해 실제 회전각에 1~2회 반복 만에 정확히 수렴한다.
    """
    T = init_T.copy()
    max_d2 = max_dist * max_dist
    inlier_cnt = 0
    iters_used = 0
    mean_err = 0.0

    for it in range(max_iter):
        iters_used = it + 1
        R = T[:2, :2]
        t = T[:2, 2]
        transformed = (src_pts @ R.T) + t

        diff = transformed[:, None, :] - dst_pts[None, :, :]
        dist2 = np.sum(diff * diff, axis=2)
        nn_idx = np.argmin(dist2, axis=1)
        min_d2 = dist2[np.arange(len(src_pts)), nn_idx]

        # 대응점 거리 한계 + 유효 법선이 있는 점 선별(법선이 부족하면 P2P 폴백)
        mask = (min_d2 < max_d2) & dst_nvalid[nn_idx]
        inlier_cnt = int(np.count_nonzero(min_d2 < max_d2))
        if np.count_nonzero(mask) < 12:
            if inlier_cnt < 12:
                break
            return icp_p2p(src_pts, dst_pts, T, max_iter=15, max_dist=max_dist, trim_pct=100.0, step_tol=step_tol)

        p = transformed[mask]
        q = dst_pts[nn_idx[mask]]
        n = dst_normals[nn_idx[mask]]

        # 잔차 r_i = n_i^T (p_i - q_i)
        r = np.sum(n * (p - q), axis=1)
        abs_r = np.abs(r)
        # Huber 가중치: 원거리 코너 점을 거리로 버리지 않고(trim 없음), 실제 대 이상치만 가중 감쇠
        w = np.where(abs_r <= huber_delta, 1.0, huber_delta / np.maximum(abs_r, 1e-9))
        mean_err = float(np.mean(abs_r))

        # 야코비안 J_i = [n_x, n_y, -p_y * n_x + p_x * n_y] (소각 선형화)
        j_theta = -p[:, 1] * n[:, 0] + p[:, 0] * n[:, 1]
        J = np.column_stack((n[:, 0], n[:, 1], j_theta))
        JW = J * w[:, None]
        H = JW.T @ J
        b = -(JW.T @ r)

        # 특징 부족(평행 복도 등) 퇴화 방지용 Levenberg-Marquardt 최소 감쇠
        H_reg = H + np.diag([1e-3, 1e-3, 1e-4])
        try:
            dx = np.linalg.solve(H_reg, b)
        except np.linalg.LinAlgError:
            break

        # 1회 스텝 폭 제한(발산 방지)
        step_trans = math.hypot(dx[0], dx[1])
        step_rot = abs(dx[2])
        if step_trans > 0.25:
            scale = 0.25 / step_trans
            dx[0] *= scale
            dx[1] *= scale
        if step_rot > 0.35:
            dx[2] *= 0.35 / step_rot

        T_delta = se2_to_mat(float(dx[0]), float(dx[1]), float(dx[2]))
        T = T_delta @ T

        if step_trans + step_rot < step_tol:
            break

    return T, {'inliers': inlier_cnt, 'iters': iters_used, 'mean_err': mean_err}


def run_odometry_sequence(scans: List[Dict[str, Any]], variant: str,
                          laser_x_offset: float = 0.103) -> Dict[str, Any]:
    """스캔 시퀀스에 지정 알고리즘 변형을 적용해 자세 궤적과 연산 시간을 반환한다."""
    kf_pts = None
    kf_normals = None
    kf_nvalid = None
    T_okf = np.eye(3, dtype=np.float64)
    T_kfc = np.eye(3, dtype=np.float64)
    prev_oc = np.eye(3, dtype=np.float64)
    last_step = np.eye(3, dtype=np.float64)

    poses: List[Tuple[float, float, float]] = []
    times_ms: List[float] = []
    hit_max_iters = 0
    kf_resets = 0

    for idx, sc in enumerate(scans):
        t0 = time.perf_counter()
        wz_prior = float(sc.get('imu_wz', 0.0))
        dt = float(sc.get('dt', 0.1))
        deskew_wz = wz_prior if ('deskew' in variant) else 0.0

        pts, beam_idx = scan_to_points(
            sc['ranges'], sc['angle_min'], sc['angle_inc'], sc['range_min'], sc['range_max'],
            laser_x_offset=laser_x_offset,
            time_increment=float(sc.get('time_increment', 0.0)),
            scan_time=float(sc.get('scan_time', 0.0)),
            deskew_wz=deskew_wz,
        )
        if len(pts) < 20:
            poses.append(poses[-1] if poses else (0.0, 0.0, 0.0))
            times_ms.append((time.perf_counter() - t0) * 1000.0)
            continue

        if kf_pts is None:
            kf_pts = pts
            kf_normals, kf_nvalid = compute_scan_normals(pts, beam_idx)
            poses.append((0.0, 0.0, 0.0))
            times_ms.append((time.perf_counter() - t0) * 1000.0)
            continue

        # 초기 추정값 선택
        if 'imu_prior' in variant and 0.002 < dt < 0.5:
            T_kfc = T_kfc @ se2_to_mat(0.0, 0.0, wz_prior * dt)
        elif 'cv_init' in variant:
            T_kfc = T_kfc @ last_step

        if variant == 'V0_baseline_f4':
            T_kfc, info = icp_p2p(pts, kf_pts, T_kfc, max_iter=18, max_dist=0.30, trim_pct=85.0, step_tol=1e-4)
            kf_thresh = 0.12
        elif variant == 'V1_kf030_notrim':
            T_kfc, info = icp_p2p(pts, kf_pts, T_kfc, max_iter=18, max_dist=0.30, trim_pct=100.0, step_tol=1e-4)
            kf_thresh = 0.30
        elif variant == 'V2_p2p_notrim_iter50':
            T_kfc, info = icp_p2p(pts, kf_pts, T_kfc, max_iter=50, max_dist=0.35, trim_pct=100.0, step_tol=1e-5)
            kf_thresh = 0.30
        elif variant.startswith('V3_plicp'):
            T_kfc, info = icp_plicp(pts, kf_pts, kf_normals, kf_nvalid, T_kfc, max_iter=25, max_dist=0.35)
            kf_thresh = 0.30
        elif variant.startswith('V4_plicp_imu'):
            T_kfc, info = icp_plicp(pts, kf_pts, kf_normals, kf_nvalid, T_kfc, max_iter=25, max_dist=0.35)
            kf_thresh = 0.30
        else:
            raise ValueError(f'Unknown variant: {variant}')

        if info.get('hit_max_iter'):
            hit_max_iters += 1

        T_oc = T_okf @ T_kfc
        last_step = np.linalg.inv(prev_oc) @ T_oc
        prev_oc = T_oc.copy()

        dx_kf, dy_kf, dyaw_kf = mat_to_se2(T_kfc)
        if math.hypot(dx_kf, dy_kf) >= kf_thresh or abs(dyaw_kf) >= kf_thresh:
            kf_pts = pts
            kf_normals, kf_nvalid = compute_scan_normals(pts, beam_idx)
            T_okf = T_oc.copy()
            T_kfc = np.eye(3, dtype=np.float64)
            kf_resets += 1

        poses.append(mat_to_se2(T_oc))
        times_ms.append((time.perf_counter() - t0) * 1000.0)

    return {
        'poses': poses,
        'compute_ms_p50': float(np.median(times_ms)),
        'compute_ms_p95': float(np.percentile(times_ms, 95)),
        'hit_max_iters': hit_max_iters,
        'kf_resets': kf_resets,
    }


def eval_gazebo_d1(run_dir: Path, variants: List[str]) -> Dict[str, Any]:
    meta = json.loads((run_dir / 'meta.json').read_text())
    smeta = meta['scan_meta']
    Z = np.load(run_dir / 'scans.npz')
    stamps, rx, ranges = Z['stamp'], Z['rx'], Z['ranges']
    R = [json.loads(l) for l in (run_dir / 'streams.jsonl').open() if l.strip()]
    T = [r for r in R if r['k'] == 'truth']
    truth_st = np.array([r['st'] for r in T])
    truth_th = np.array([r['th'] for r in T])

    # 세그먼트 추출
    segs, cur = [], None
    for r in R:
        if r['k'] == 'seg':
            if cur:
                cur['end'] = r['rx']
                segs.append(cur)
            cur = {'label': r['label'], 'wz': r['wz'], 'start': r['rx']}
    if cur:
        cur['end'] = R[-1]['rx']
        segs.append(cur)
    segs = [s for s in segs if s['label'].startswith('rot_')]

    scans = []
    for i in range(len(stamps)):
        dt = float(stamps[i] - stamps[i - 1]) if i > 0 else 0.1
        scans.append({
            'ranges': ranges[i],
            'angle_min': smeta['angle_min'],
            'angle_inc': smeta['inc'],
            'range_min': smeta['range_min'],
            'range_max': smeta['range_max'],
            'dt': dt,
        })

    # 각 스캔 시각의 GT yaw
    gt_yaws = []
    for t in stamps:
        j = int(np.argmin(np.abs(truth_st - t)))
        gt_yaws.append(float(truth_th[j]))
    gt_unwrap = unwrap_angles(gt_yaws)

    out = {}
    for var in variants:
        res = run_odometry_sequence(scans, var)
        est_unwrap = unwrap_angles([p[2] for p in res['poses']])
        seg_res = []
        for s in segs:
            idx = [i for i in range(len(rx)) if s['start'] <= rx[i] <= s['end'] + 3.0]
            if len(idx) < 3:
                continue
            di = float(est_unwrap[idx[-1]] - est_unwrap[idx[0]])
            dt_ = float(gt_unwrap[idx[-1]] - gt_unwrap[idx[0]])
            err_pct = 100.0 * (di - dt_) / dt_ if abs(dt_) > 1e-6 else 0.0
            seg_res.append({'seg': s['label'], 'truth_rad': round(dt_, 4), 'est_rad': round(di, 4), 'err_pct': round(err_pct, 2)})
        mean_abs_err = float(np.mean([abs(x['err_pct']) for x in seg_res])) if seg_res else None
        out[var] = {
            'segments': seg_res,
            'mean_abs_err_pct': round(mean_abs_err, 2) if mean_abs_err is not None else None,
            'compute_ms_p50': round(res['compute_ms_p50'], 2),
            'compute_ms_p95': round(res['compute_ms_p95'], 2),
            'hit_max_iters': res['hit_max_iters'],
            'kf_resets': res['kf_resets'],
        }
    return out


def eval_real_bag(db_path: Path, variants: List[str]) -> Dict[str, Any]:
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu, LaserScan

    con = sqlite3.connect(f'file:{db_path}?mode=ro', uri=True)
    topics = dict(con.execute('SELECT name, id FROM topics').fetchall())

    imu_t, imu_wz = [], []
    for _, d in con.execute('SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp', (topics['/imu'],)):
        m = deserialize_message(d, Imu)
        imu_t.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
        imu_wz.append(float(m.angular_velocity.z))
    imu_t = np.asarray(imu_t)
    imu_wz = np.asarray(imu_wz)
    stat = np.abs(imu_wz) < 0.015
    bias = float(np.median(imu_wz[stat])) if np.any(stat) else 0.0
    imu_wz_clean = imu_wz - bias

    imu_int = np.zeros_like(imu_t)
    for i in range(1, len(imu_t)):
        dt = imu_t[i] - imu_t[i - 1]
        imu_int[i] = imu_int[i - 1] + (imu_wz_clean[i] * dt if 0 < dt < 0.2 else 0.0)

    # 회전 구간(IMU |wz| > 0.12 rad/s, 1.0 s 이상) 추출
    turning = np.abs(imu_wz_clean) > 0.12
    idx = np.where(turning)[0]
    turn_windows = []
    if len(idx):
        splits = np.where(np.diff(idx) > 20)[0] + 1
        for g in np.split(idx, splits):
            if imu_t[g[-1]] - imu_t[g[0]] >= 1.0:
                d_imu = float(imu_int[g[-1]] - imu_int[g[0]])
                if abs(d_imu) >= 0.3:
                    turn_windows.append((float(imu_t[g[0]]), float(imu_t[g[-1]]), d_imu))

    scans = []
    scan_ts = []
    for _, d in con.execute('SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp', (topics['/scan'],)):
        m = deserialize_message(d, LaserScan)
        t_s = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        dt = float(t_s - scan_ts[-1]) if scan_ts else 0.1
        # 스캔 구간 평균 IMU 각속도(사전 추정 및 deskew용)
        if scan_ts:
            mask = (imu_t >= scan_ts[-1]) & (imu_t <= t_s)
            wz_avg = float(np.mean(imu_wz_clean[mask])) if np.any(mask) else float(np.interp(t_s, imu_t, imu_wz_clean))
        else:
            wz_avg = float(np.interp(t_s, imu_t, imu_wz_clean))
        scan_ts.append(t_s)
        scans.append({
            'ranges': np.asarray(m.ranges, dtype=np.float64),
            'angle_min': float(m.angle_min),
            'angle_inc': float(m.angle_increment),
            'range_min': float(m.range_min),
            'range_max': float(m.range_max),
            'time_increment': float(m.time_increment),
            'scan_time': float(m.scan_time),
            'dt': dt,
            'imu_wz': wz_avg,
        })
    scan_ts_arr = np.asarray(scan_ts)

    out = {'n_scans': len(scans), 'n_turns': len(turn_windows), 'gyro_bias': round(bias, 6), 'variants': {}}
    for var in variants:
        res = run_odometry_sequence(scans, var)
        est_unwrap = unwrap_angles([p[2] for p in res['poses']])
        tot_imu = tot_est = 0.0
        turn_errs = []
        for t0, t1, d_imu in turn_windows:
            d_est = float(np.interp(t1, scan_ts_arr, est_unwrap) - np.interp(t0, scan_ts_arr, est_unwrap))
            tot_imu += abs(d_imu)
            tot_est += abs(d_est)
            turn_errs.append(round(100.0 * (d_est - d_imu) / d_imu, 2))
        sum_err_pct = 100.0 * (tot_est - tot_imu) / tot_imu if tot_imu > 0 else 0.0
        out['variants'][var] = {
            'sum_turn_err_pct': round(sum_err_pct, 2),
            'per_turn_err_pct': turn_errs,
            'compute_ms_p50': round(res['compute_ms_p50'], 2),
            'compute_ms_p95': round(res['compute_ms_p95'], 2),
            'hit_max_iters': res['hit_max_iters'],
        }
    return out


def main():
    repo = Path('/home/USER_NAME/school/2026-2/Capstone1_limo')
    out_dir = Path(sys.argv[1])
    out_dir.mkdir(parents=True, exist_ok=True)

    gz_variants = ['V0_baseline_f4', 'V1_kf030_notrim', 'V2_p2p_notrim_iter50', 'V3_plicp']
    real_variants = ['V0_baseline_f4', 'V1_kf030_notrim', 'V2_p2p_notrim_iter50', 'V3_plicp', 'V4_plicp_imu_prior', 'V4_plicp_imu_prior_deskew']

    report = {
        'gazebo_d1_rot_open': eval_gazebo_d1(repo / 'local_data/raw_results/nav2_d3_claude_20261122/d1_rot_open/run', gz_variants),
        'gazebo_d1_rot_spawnA1': eval_gazebo_d1(repo / 'local_data/raw_results/nav2_d3_claude_20261122/d1_rot_spawnA1/run', gz_variants),
        'real_20261119_auto_map_full': eval_real_bag(repo / 'local_data/raw_results/limo_runs/20261119_auto_map_full/rosbag/limo_run_bag_0.db3', real_variants),
        'real_20261119_auto_map_resumed': eval_real_bag(repo / 'local_data/raw_results/limo_runs/20261119_auto_map_resumed/rosbag/limo_run_bag_resumed_0.db3', real_variants),
    }
    (out_dir / 'icp_ablation_report.json').write_text(json.dumps(report, indent=2, ensure_ascii=False))
    print(json.dumps(report, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
