#!/usr/bin/env python3
"""[Claude-05 2026-11-30] F4(점대점 ICP)의 '설정값만' 바꿨을 때 회전 오차를 실차 기록으로 비교한다(오프라인, ROS 노드 없음).

왜: G4h1 비교(icp_ablation_experiment.py)는 여러 값을 한꺼번에 바꾼 변형만 있어, 코드 수정 없이 매개변수로 바꿀 수 있는
    값 가운데 어느 것이 효과가 있는지 알 수 없다. 노드의 매개변수(분산 빌드판)는 max_icp_iterations,
    max_correspondence_dist, trim_percentile, keyframe_threshold 넷이다. 수렴 판정값 1e-4는 코드에 고정이라 그대로 둔다.
데이터 흐름: 실차 rosbag의 /scan → 점대점 ICP(G4h1 함수 그대로) → 누적 yaw[rad] → 회전 구간마다 /imu wz[rad/s] 적분과 비교.
좌표: base_footprint, 라이다 x 오프셋 0.103 m. 각도 rad, 거리 m.
한계: 기준이 참값이 아니라 IMU 자이로 적분(정지 구간 중앙값 편향 제거)이다. 병진 오차는 평가하지 않는다. 실차 노드 실행이 아니다.
      안전 판단·문턱값·제품 코드는 바꾸지 않는다.
사용: python3 -B f4_settings_replay.py <새 출력 json>
"""
import json
import sys
import time
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / 'experiments/d5_p1_icp_amcl_20261128_G4h1/scripts'))
import icp_ablation_experiment as g                                           # noqa: E402  (읽기만, -B로 캐시를 남기지 않는다)

# 이름: (반복 상한, 대응 거리[m], 절사 백분위[%], 키프레임 문턱[m|rad]). 첫 줄은 현행 노드 기본값.
BASE = (18, 0.30, 85.0, 0.12)
VARIANTS = {
    'S0_default': BASE,
    'S1_iter50': (50, 0.30, 85.0, 0.12),
    'S2_trim100': (18, 0.30, 100.0, 0.12),
    'S3_kf030': (18, 0.30, 85.0, 0.30),
    'S4_iter50_trim100': (50, 0.30, 100.0, 0.12),
    'S5_all_four': (50, 0.35, 100.0, 0.30),
}


def run_sequence(scans, variant, laser_x_offset=0.103):
    """G4h1 run_odometry_sequence의 점대점 경로와 같은 누적 방식. 다른 점은 설정값을 표에서 읽는 것뿐이다."""
    max_iter, max_dist, trim, kf = VARIANTS[variant]
    kf_pts = None
    t_odom_kf, t_kf_cur = np.eye(3), np.eye(3)
    poses, times_ms, hit = [], [], 0
    for sc in scans:
        t0 = time.perf_counter()
        pts, _ = g.scan_to_points(sc['ranges'], sc['angle_min'], sc['angle_inc'], sc['range_min'], sc['range_max'],
                                  laser_x_offset=laser_x_offset)
        if len(pts) < 20 or kf_pts is None:
            if len(pts) >= 20:
                kf_pts = pts
            poses.append(poses[-1] if poses else (0.0, 0.0, 0.0))
            times_ms.append((time.perf_counter() - t0) * 1000.0)
            continue
        t_kf_cur, info = g.icp_p2p(pts, kf_pts, t_kf_cur, max_iter=max_iter, max_dist=max_dist, trim_pct=trim, step_tol=1e-4)
        hit += bool(info.get('hit_max_iter'))
        t_odom_cur = t_odom_kf @ t_kf_cur
        dx, dy, dyaw = g.mat_to_se2(t_kf_cur)
        if np.hypot(dx, dy) >= kf or abs(dyaw) >= kf:
            kf_pts, t_odom_kf, t_kf_cur = pts, t_odom_cur.copy(), np.eye(3)
        poses.append(g.mat_to_se2(t_odom_cur))
        times_ms.append((time.perf_counter() - t0) * 1000.0)
    return {'poses': poses, 'compute_ms_p50': float(np.median(times_ms)),
            'compute_ms_p95': float(np.percentile(times_ms, 95)), 'hit_max_iters': hit, 'kf_resets': 0}


def main():
    out = Path(sys.argv[1])
    if out.exists():
        raise SystemExit('이미 있는 결과 파일: %s' % out)
    g.run_odometry_sequence = run_sequence                     # eval_real_bag이 부르는 함수를 이 표 방식으로 바꾼다
    bags = {'real_20261119_auto_map_full': '20261119_auto_map_full/rosbag/limo_run_bag_0.db3',
            'real_20261119_auto_map_resumed': '20261119_auto_map_resumed/rosbag/limo_run_bag_resumed_0.db3'}
    result = {'variants': VARIANTS, 'step_tol': 1e-4, 'reference': '/imu wz integral', 'bags': {}}
    for name, rel in bags.items():
        result['bags'][name] = g.eval_real_bag(REPO / 'local_data/raw_results/limo_runs' / rel, list(VARIANTS))
        for v, r in result['bags'][name]['variants'].items():
            print(name, v, 'sum_turn_err_pct', r['sum_turn_err_pct'], 'p50_ms', r['compute_ms_p50'],
                  'p95_ms', r['compute_ms_p95'], 'hit_max', r['hit_max_iters'], flush=True)
    with out.open('x') as f:
        json.dump(result, f, indent=1)


if __name__ == '__main__':
    main()
