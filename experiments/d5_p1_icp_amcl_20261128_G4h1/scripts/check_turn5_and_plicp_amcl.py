#!/usr/bin/env python3
"""D5 P1 추가 검증: 실차 Turn #5 deskew 부호 이상 원인 및 PLICP 적용 시 AMCL 특이점 감소 여부 확인."""
from __future__ import annotations

import json
import math
import sqlite3
import sys
from pathlib import Path
from typing import Any, Dict, List, Tuple

import numpy as np
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, LaserScan

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / 'candidate'))

import amcl_motion_model_eval as am  # noqa: E402
import icp_ablation_experiment as ab  # noqa: E402
from plicp_odom_core import PlIcpConfig, PlIcpOdometryEstimator  # noqa: E402


def poses_to_amcl_deltas(
    poses: List[Tuple[float, float, float]],
    update_min_d: float = 0.25,
    update_min_a: float = 0.20,
) -> List[Tuple[Tuple[float, float, float], Tuple[float, float, float]]]:
    deltas = []
    last = poses[0]
    for p in poses[1:]:
        dx = p[0] - last[0]
        dy = p[1] - last[1]
        dth = am.wrap_angle(p[2] - last[2])
        if abs(dx) > update_min_d or abs(dy) > update_min_d or abs(dth) > update_min_a:
            deltas.append((last, (dx, dy, dth)))
            last = p
    return deltas


def analyze_bag(db_path: Path) -> Dict[str, Any]:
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
    imu_wz_c = imu_wz - bias
    imu_int = np.zeros_like(imu_t)
    for i in range(1, len(imu_t)):
        dt = imu_t[i] - imu_t[i - 1]
        imu_int[i] = imu_int[i - 1] + (imu_wz_c[i] * dt if 0 < dt < 0.2 else 0.0)

    odom_t, odom_vx = [], []
    for _, d in con.execute('SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp', (topics['/odom'],)):
        m = deserialize_message(d, Odometry)
        odom_t.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
        odom_vx.append(float(m.twist.twist.linear.x))
    odom_t = np.asarray(odom_t)
    odom_vx = np.asarray(odom_vx)

    turning = np.abs(imu_wz_c) > 0.12
    idx = np.where(turning)[0]
    turns = []
    if len(idx):
        splits = np.where(np.diff(idx) > 20)[0] + 1
        for g in np.split(idx, splits):
            if imu_t[g[-1]] - imu_t[g[0]] >= 1.0:
                d_imu = float(imu_int[g[-1]] - imu_int[g[0]])
                if abs(d_imu) >= 0.3:
                    turns.append((float(imu_t[g[0]]), float(imu_t[g[-1]]), d_imu))

    scans = []
    scan_ts = []
    for _, d in con.execute('SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp', (topics['/scan'],)):
        m = deserialize_message(d, LaserScan)
        t_s = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        prev = scan_ts[-1] if scan_ts else t_s - 0.1
        mask = (imu_t >= prev) & (imu_t <= t_s)
        wz_avg = float(np.mean(imu_wz_c[mask])) if np.any(mask) else float(np.interp(t_s, imu_t, imu_wz_c))
        vx_avg = float(np.interp(t_s, odom_t, odom_vx)) if len(odom_t) else 0.0
        scan_ts.append(t_s)
        scans.append({
            'ranges': np.asarray(m.ranges, dtype=np.float64),
            'angle_min': float(m.angle_min),
            'angle_inc': float(m.angle_increment),
            'range_min': float(m.range_min),
            'range_max': float(m.range_max),
            'time_increment': float(m.time_increment),
            'scan_time': float(m.scan_time),
            't': t_s,
            'dt': float(t_s - prev),
            'imu_wz': wz_avg,
            'odom_vx': vx_avg,
        })
    scan_ts_arr = np.asarray(scan_ts)

    def run_plicp_cfg(enable_deskew: bool, deskew_sign: float = 1.0, include_vx: bool = False) -> Tuple[List[Tuple[float, float, float]], List[bool]]:
        cfg = PlIcpConfig(enable_imu_prior=True, enable_deskew=enable_deskew, deskew_sign=deskew_sign)
        est = PlIcpOdometryEstimator(cfg)
        poses: List[Tuple[float, float, float]] = []
        degens: List[bool] = []
        for sc in scans:
            r = est.step(
                sc['ranges'],
                sc['t'],
                sc['angle_min'],
                sc['angle_inc'],
                sc['range_min'],
                sc['range_max'],
                imu_wz=sc['imu_wz'],
                odom_vx=sc['odom_vx'] if include_vx else 0.0,
                time_increment=sc['time_increment'],
                scan_time=sc['scan_time'],
            )
            if r is None:
                poses.append(poses[-1] if poses else (0.0, 0.0, 0.0))
                degens.append(True)
            else:
                poses.append((r.x, r.y, r.yaw))
                degens.append(r.degenerate)
        return poses, degens

    variants: Dict[str, Tuple[List[Tuple[float, float, float]], List[bool]]] = {
        'V0_baseline_f4': (ab.run_odometry_sequence(scans, 'V0_baseline_f4')['poses'], [False] * len(scans)),
        'PLICP_imu_no_deskew': run_plicp_cfg(False),
        'PLICP_deskew_pos_wz': run_plicp_cfg(True, +1.0, False),
        'PLICP_deskew_neg_wz': run_plicp_cfg(True, -1.0, False),
        'PLICP_deskew_pos_wzvx': run_plicp_cfg(True, +1.0, True),
        'PLICP_deskew_neg_wzvx': run_plicp_cfg(True, -1.0, True),
    }

    summary = {}
    for name, (poses, degens) in variants.items():
        est_u = ab.unwrap_angles([p[2] for p in poses])
        tot_imu = tot_est = 0.0
        turn_errs = []
        for t0, t1, d_imu in turns:
            d_est = float(np.interp(t1, scan_ts_arr, est_u) - np.interp(t0, scan_ts_arr, est_u))
            tot_imu += abs(d_imu)
            tot_est += abs(d_est)
            turn_errs.append(round(100.0 * (d_est - d_imu) / d_imu, 2))
        deltas = poses_to_amcl_deltas(poses)
        amcl_eval = am.eval_deltas(deltas, n_particles=800, seed=7)
        summary[name] = {
            'sum_turn_err_pct': round(100.0 * (tot_est - tot_imu) / tot_imu, 2),
            'per_turn_err_pct': turn_errs,
            'degenerate_steps': sum(1 for d in degens if d),
            'amcl_updates': len(deltas),
            'amcl_diff_default_sing': amcl_eval['diff_default_a0.2']['singularity_events'],
            'amcl_diff_default_step_xy': amcl_eval['diff_default_a0.2']['single_step_max_var_xy'],
            'amcl_diff_default_step_yaw': amcl_eval['diff_default_a0.2']['single_step_max_var_yaw'],
            'amcl_omni_tuned_sing': amcl_eval['omni_tuned_low_strafe']['singularity_events'],
            'amcl_omni_tuned_step_xy': amcl_eval['omni_tuned_low_strafe']['single_step_max_var_xy'],
            'amcl_omni_tuned_step_yaw': amcl_eval['omni_tuned_low_strafe']['single_step_max_var_yaw'],
        }

    # Turn 5 세부(존재할 경우)
    turn_details = []
    for ti, (t0, t1, d_imu) in enumerate(turns):
        vx_seg = odom_vx[(odom_t >= t0) & (odom_t <= t1)]
        turn_details.append({
            'turn': ti + 1,
            't_rel_s': [round(t0 - scan_ts_arr[0], 2), round(t1 - scan_ts_arr[0], 2)],
            'd_imu_rad': round(d_imu, 4),
            'vx_med': round(float(np.median(vx_seg)), 3) if len(vx_seg) else 0.0,
        })
    return {'n_scans': len(scans), 'turns': turn_details, 'summary': summary}


def main() -> None:
    repo = Path('/home/USER_NAME/school/2026-2/Capstone1_limo')
    out_path = Path(sys.argv[1])
    out_path.parent.mkdir(parents=True, exist_ok=True)
    res = {
        'real_20261119_auto_map_full': analyze_bag(repo / 'local_data/raw_results/limo_runs/20261119_auto_map_full/rosbag/limo_run_bag_0.db3'),
        'real_20261119_auto_map_resumed': analyze_bag(repo / 'local_data/raw_results/limo_runs/20261119_auto_map_resumed/rosbag/limo_run_bag_resumed_0.db3'),
    }
    out_path.write_text(json.dumps(res, indent=2, ensure_ascii=False))
    print(json.dumps(res, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
