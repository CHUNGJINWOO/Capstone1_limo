#!/usr/bin/env python3
"""[Claude-05 2026-11-30] f4_settings_replay.py의 추가 재생: 대응 거리 0.30 m를 유지한 조합(S6)과 현행(S0)의 inlier 수 비교.

왜: Safety Gate는 ICP inlier 수(기준 100)로 위치추정 저하를 판정한다. 대응 거리를 넓히면 inlier가 늘어 판정이 느슨해지므로
    0.30을 유지한 조합이 회전 오차를 얼마나 줄이는지, 그리고 inlier 수가 어느 방향으로 변하는지 확인한다.
방법: 첫 스크립트의 표에 S6을 두고, G4h1 icp_p2p의 반환값(inliers, 마지막 반복의 대응점 수)을 스캔마다 모은다. 오프라인, 노드 없음.
한계: 첫 스크립트와 같다(IMU 기준, 병진·동적 장애물 미평가). inlier 수는 노드 진단값과 세는 시점이 완전히 같다고 확인하지 않았다.
사용: python3 -B f4_settings_replay_s6.py <새 출력 json>
"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import f4_settings_replay as r                                                # noqa: E402

g = r.g


def main():
    out = Path(sys.argv[1])
    if out.exists():
        raise SystemExit('이미 있는 결과 파일: %s' % out)
    r.VARIANTS.clear()
    r.VARIANTS.update({'S0_default': r.BASE, 'S6_dist030_rest': (50, 0.30, 100.0, 0.30)})
    original_icp, counts = g.icp_p2p, []

    def icp_counting(*args, **kwargs):
        pose, info = original_icp(*args, **kwargs)
        counts.append(int(info['inliers']))
        return pose, info

    def run_with_counts(scans, variant, laser_x_offset=0.103):
        counts.clear()
        res = r.run_sequence(scans, variant, laser_x_offset)
        c = np.asarray(counts)
        stats[variant] = {'n': int(c.size), 'min': int(c.min()), 'p01': float(np.percentile(c, 1)),
                          'p50': float(np.median(c)), 'below_100': int(np.count_nonzero(c < 100))}
        return res

    g.icp_p2p = icp_counting
    g.run_odometry_sequence = run_with_counts
    bags = {'real_20261119_auto_map_full': '20261119_auto_map_full/rosbag/limo_run_bag_0.db3',
            'real_20261119_auto_map_resumed': '20261119_auto_map_resumed/rosbag/limo_run_bag_resumed_0.db3'}
    result = {'variants': r.VARIANTS, 'step_tol': 1e-4, 'reference': '/imu wz integral', 'bags': {}}
    for name, rel in bags.items():
        stats = {}
        result['bags'][name] = g.eval_real_bag(r.REPO / 'local_data/raw_results/limo_runs' / rel, list(r.VARIANTS))
        for v, row in result['bags'][name]['variants'].items():
            row['inliers'] = stats[v]
            print(name, v, 'sum_turn_err_pct', row['sum_turn_err_pct'], 'worst', max(row['per_turn_err_pct'], key=abs),
                  'p95_ms', row['compute_ms_p95'], 'inliers', stats[v], flush=True)
    with out.open('x') as f:
        json.dump(result, f, indent=1)


if __name__ == '__main__':
    main()
