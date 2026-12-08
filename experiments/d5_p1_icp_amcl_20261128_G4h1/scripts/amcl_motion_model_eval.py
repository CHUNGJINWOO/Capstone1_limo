#!/usr/bin/env python3
"""D5 P1: Nav2 Humble AMCL DifferentialMotionModel vs OmniMotionModel 정량 비교 실험.

Nav2 Humble 공식 C++ 소스(differential_motion_model.cpp, omni_motion_model.cpp)의
동일 수식을 Python으로 재현하여:
  1. 실차 LIMO rosbag(20261119_auto_map_full, 20261119_auto_map_resumed)의 실제 /odom 및 /odometry/lidar_odom
  2. 제자리 회전 시 4륜 차동 구동(skid-steer) 옆 밀림(lateral slip 0.005~0.025 m)
  3. 직진 및 곡선 주행 시 횡방향(strafe) 가상 분산 부작용
을 정량 비교하고, D5 게이트 임계값(var_xy <= 0.25 m², var_yaw <= 0.20 rad²) 기준을 평가한다.
"""
from __future__ import annotations

import json
import math
import sqlite3
import sys
from pathlib import Path
from typing import Any, Dict, List, Tuple

import numpy as np


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def yaw_q(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def diff_motion_step(particles: np.ndarray, old_pose: Tuple[float, float, float],
                     delta: Tuple[float, float, float],
                     a1: float, a2: float, a3: float, a4: float,
                     rng: np.random.Generator) -> Tuple[np.ndarray, bool]:
    """nav2_amcl::DifferentialMotionModel::odometryUpdate 동일 구현."""
    dx, dy, dth = delta
    trans = math.hypot(dx, dy)
    singularity = False
    if trans < 0.01:
        rot1 = 0.0
    else:
        rot1 = wrap_angle(math.atan2(dy, dx) - old_pose[2])
        if abs(dth) > 0.05 and abs(wrap_angle(rot1)) > 0.7:
            singularity = True
    rot2 = wrap_angle(dth - rot1)

    r1_n = min(abs(wrap_angle(rot1)), abs(wrap_angle(rot1 - math.pi)))
    r2_n = min(abs(wrap_angle(rot2)), abs(wrap_angle(rot2 - math.pi)))

    s_rot1 = math.sqrt(a1 * r1_n * r1_n + a2 * trans * trans)
    s_trans = math.sqrt(a3 * trans * trans + a4 * r1_n * r1_n + a4 * r2_n * r2_n)
    s_rot2 = math.sqrt(a1 * r2_n * r2_n + a2 * trans * trans)

    n = len(particles)
    r1_hat = rot1 - rng.normal(0.0, s_rot1, n)
    t_hat = trans - rng.normal(0.0, s_trans, n)
    r2_hat = rot2 - rng.normal(0.0, s_rot2, n)

    out = particles.copy()
    out[:, 0] += t_hat * np.cos(out[:, 2] + r1_hat)
    out[:, 1] += t_hat * np.sin(out[:, 2] + r1_hat)
    out[:, 2] = np.arctan2(np.sin(out[:, 2] + r1_hat + r2_hat), np.cos(out[:, 2] + r1_hat + r2_hat))
    return out, singularity


def omni_motion_step(particles: np.ndarray, old_pose: Tuple[float, float, float],
                     delta: Tuple[float, float, float],
                     a1: float, a2: float, a3: float, a4: float, a5: float,
                     rng: np.random.Generator) -> np.ndarray:
    """nav2_amcl::OmniMotionModel::odometryUpdate 동일 구현."""
    dx, dy, dth = delta
    trans = math.hypot(dx, dy)
    rot = dth

    s_trans = math.sqrt(a3 * trans * trans + a4 * rot * rot)
    s_rot = math.sqrt(a1 * rot * rot + a2 * trans * trans)
    s_strafe = math.sqrt(a4 * rot * rot + a5 * trans * trans)

    n = len(particles)
    t_hat = trans + rng.normal(0.0, s_trans, n)
    r_hat = rot + rng.normal(0.0, s_rot, n)
    st_hat = rng.normal(0.0, s_strafe, n)

    bearing_rel = wrap_angle(math.atan2(dy, dx) - old_pose[2]) if trans > 1e-9 else 0.0
    out = particles.copy()
    bearing = out[:, 2] + bearing_rel
    cb = np.cos(bearing)
    sb = np.sin(bearing)
    out[:, 0] += t_hat * cb + st_hat * sb
    out[:, 1] += t_hat * sb - st_hat * cb
    out[:, 2] = np.arctan2(np.sin(out[:, 2] + r_hat), np.cos(out[:, 2] + r_hat))
    return out


def pf_cov(particles: np.ndarray) -> Tuple[float, float, float]:
    """파티클 공분산 (var_x, var_y, var_yaw) 계산."""
    vx = float(np.var(particles[:, 0]))
    vy = float(np.var(particles[:, 1]))
    # 원형 평균 기반 yaw 분산
    s = float(np.mean(np.sin(particles[:, 2])))
    c = float(np.mean(np.cos(particles[:, 2])))
    mean_y = math.atan2(s, c)
    dy = np.arctan2(np.sin(particles[:, 2] - mean_y), np.cos(particles[:, 2] - mean_y))
    vyaw = float(np.var(dy))
    return vx, vy, vyaw


def eval_deltas(deltas: List[Tuple[Tuple[float, float, float], Tuple[float, float, float]]],
                n_particles: int = 1000, seed: int = 7) -> Dict[str, Any]:
    """동일 오도메트리 증분 시퀀스에 대해 4가지 AMCL 운동 모델 설정의 분산·특이점을 비교한다."""
    configs = {
        'diff_default_a0.2': ('diff', 0.2, 0.2, 0.2, 0.2, 0.2),
        'diff_tuned_a1_0.05': ('diff', 0.05, 0.2, 0.2, 0.2, 0.2),
        'omni_default_a0.2': ('omni', 0.2, 0.2, 0.2, 0.2, 0.2),
        'omni_tuned_low_strafe': ('omni', 0.15, 0.1, 0.1, 0.08, 0.02),
    }
    res = {}
    for name, (kind, a1, a2, a3, a4, a5) in configs.items():
        rng = np.random.default_rng(seed)
        p = np.zeros((n_particles, 3), dtype=np.float64)
        max_vx = max_vy = max_vyaw = 0.0
        sing_cnt = 0
        # 5 스텝마다 AMCL 스캔 업데이트(리샘플링/수축 모의) 또는 단일 스텝 최대 분산 측정
        max_step_vx = max_step_vy = max_step_vyaw = 0.0
        for old_pose, delta in deltas:
            p_single = np.zeros((n_particles, 3), dtype=np.float64)
            p_single[:, 2] = old_pose[2]
            if kind == 'diff':
                p, sing = diff_motion_step(p, old_pose, delta, a1, a2, a3, a4, rng)
                p_single, _ = diff_motion_step(p_single, old_pose, delta, a1, a2, a3, a4, rng)
                if sing:
                    sing_cnt += 1
            else:
                p = omni_motion_step(p, old_pose, delta, a1, a2, a3, a4, a5, rng)
                p_single = omni_motion_step(p_single, old_pose, delta, a1, a2, a3, a4, a5, rng)

            vx, vy, vyaw = pf_cov(p)
            svx, svy, svyaw = pf_cov(p_single)
            max_vx, max_vy, max_vyaw = max(max_vx, vx), max(max_vy, vy), max(max_vyaw, vyaw)
            max_step_vx, max_step_vy, max_step_vyaw = max(max_step_vx, svx), max(max_step_vy, svy), max(max_step_vyaw, svyaw)

        res[name] = {
            'single_step_max_var_xy': round(max(max_step_vx, max_step_vy), 4),
            'single_step_max_var_yaw': round(max_step_vyaw, 4),
            'cum_max_var_xy': round(max(max_vx, max_vy), 4),
            'cum_max_var_yaw': round(max_vyaw, 4),
            'singularity_events': sing_cnt,
            'd5_gate_pass_single_step': (max(max_step_vx, max_step_vy) <= 0.25 and max_step_vyaw <= 0.20),
        }
    return res


def extract_amcl_deltas_from_bag(db_path: Path, topic: str,
                                 update_min_d: float = 0.25, update_min_a: float = 0.20) -> List[Tuple[Tuple[float, float, float], Tuple[float, float, float]]]:
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry

    con = sqlite3.connect(f'file:{db_path}?mode=ro', uri=True)
    topics = dict(con.execute('SELECT name, id FROM topics').fetchall())
    deltas = []
    last_pose = None
    for _, d in con.execute('SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp', (topics[topic],)):
        m = deserialize_message(d, Odometry)
        pose = (float(m.pose.pose.position.x), float(m.pose.pose.position.y), yaw_q(m.pose.pose.orientation))
        if last_pose is None:
            last_pose = pose
            continue
        dx = pose[0] - last_pose[0]
        dy = pose[1] - last_pose[1]
        dth = wrap_angle(pose[2] - last_pose[2])
        if abs(dx) > update_min_d or abs(dy) > update_min_d or abs(dth) > update_min_a:
            deltas.append((last_pose, (dx, dy, dth)))
            last_pose = pose
    return deltas


def main():
    repo = Path('/home/USER_NAME/school/2026-2/Capstone1_limo')
    out_dir = Path(sys.argv[1])
    out_dir.mkdir(parents=True, exist_ok=True)

    # 1. 합성 시나리오 (skid-steer 제자리 회전 옆 밀림 vs 직진)
    # 1a: 제자리 회전 0.22 rad 동안 옆 밀림 1.8 cm (P0-2 s11 실측 재현)
    yaw_cur = 0.0
    skid_inplace = []
    for _ in range(10):
        old_p = (0.0, 0.0, yaw_cur)
        # 로봇 기준 좌측 1.8 cm 옆 밀림 + 0.22 rad 회전
        lat = 0.018
        dx = -lat * math.sin(yaw_cur)
        dy = lat * math.cos(yaw_cur)
        skid_inplace.append((old_p, (dx, dy, 0.22)))
        yaw_cur = wrap_angle(yaw_cur + 0.22)

    # 1b: 순수 직진 (0.26 m × 10스텝 = 2.6 m) — Omni의 횡방향 strafe 분산 부작용 확인
    straight_motion = [((i * 0.26, 0.0, 0.0), (0.26, 0.0, 0.0)) for i in range(10)]

    # 2. 실차 rosbag 오도메트리 증분 추출 (update_min_d=0.25, update_min_a=0.20)
    bag1 = repo / 'local_data/raw_results/limo_runs/20261119_auto_map_full/rosbag/limo_run_bag_0.db3'
    bag2 = repo / 'local_data/raw_results/limo_runs/20261119_auto_map_resumed/rosbag/limo_run_bag_resumed_0.db3'

    d_real1_icp = extract_amcl_deltas_from_bag(bag1, '/odometry/lidar_odom')
    d_real1_wh = extract_amcl_deltas_from_bag(bag1, '/odom')
    d_real2_icp = extract_amcl_deltas_from_bag(bag2, '/odometry/lidar_odom')

    report = {
        'synthetic_skid_inplace_1p8cm': {
            'n_updates': len(skid_inplace),
            'models': eval_deltas(skid_inplace),
        },
        'synthetic_straight_2p6m': {
            'n_updates': len(straight_motion),
            'models': eval_deltas(straight_motion),
        },
        'real_bag_full_icp_odom': {
            'n_updates': len(d_real1_icp),
            'models': eval_deltas(d_real1_icp),
        },
        'real_bag_full_wheel_odom': {
            'n_updates': len(d_real1_wh),
            'models': eval_deltas(d_real1_wh),
        },
        'real_bag_resumed_icp_odom': {
            'n_updates': len(d_real2_icp),
            'models': eval_deltas(d_real2_icp),
        },
    }
    (out_dir / 'amcl_motion_eval.json').write_text(json.dumps(report, indent=2, ensure_ascii=False))
    print(json.dumps(report, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
