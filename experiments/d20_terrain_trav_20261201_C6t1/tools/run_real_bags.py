#!/usr/bin/env python3
"""실차 정지 Depth 기록(읽기 전용)에 지형 분석을 적용. 사용(ROS source 뒤): python3 -s -B tools/run_real_bags.py <run_id>

정답 지형이 없으므로 '평평한 빈 바닥' 기록의 위험 오표시율과 장애물 장면의 정성 확인만 한다. 낙하·계단·경사의 실차 검증이 아니다.
장착값: 같은 기록의 바닥 맞춤 추정(calibrate)과 사용자 실측 기준(0.19 m, pitch 0) 두 가지로 각각 분석해 차이를 보인다.
"""
import json
import math
import sys
import time
from collections import Counter
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'terrain'))
sys.path.insert(0, str(ROOT / 'tools'))
import analyze as A                           # noqa: E402
import calibrate_bag as CB                    # noqa: E402
import geometry as G                          # noqa: E402
from run_synth import draw                    # noqa: E402

LIMO = Path('/home/USER_NAME/school/2026-2/Capstone1_limo/local_data/raw_results/limo_runs')
BAGS = {
    'flat_1127_a': LIMO / '20261127T093303_session_v3b_static_record_flat_floor_static_01/run_v3_static_record_flat_floor_static_01_20261127T093303/bag',
    'flat_1127_b': LIMO / '20261127T100235_session_v3b_static_record_flat_floor_static_02/run_v3_static_record_flat_floor_static_02_20261127T100234/bag',
    'chair_wardrobe_1127': LIMO / '20261127T085244_session_v3b_static_record_chair_wardrobe_static_03/run_v3_static_record_chair_wardrobe_static_03_20261127T085244/bag',
    'f5depth_1130': LIMO / '20261130_field_192001/data/181450_f5depth/bag',
}


def main():
    out = ROOT / 'runs' / sys.argv[1]
    out.mkdir(parents=False, exist_ok=False)
    summary = {}
    for name, bag in BAGS.items():
        cal = CB.run(bag)
        (out / ('calib_%s.json' % name)).write_text(json.dumps(cal, indent=1, ensure_ascii=False, default=str))
        depths, info, tf, _, _ = CB.read_bag(bag, 40)
        intr = dict(width=info.width, height=info.height, fx=info.k[0], fy=info.k[4], cx=info.k[2], cy=info.k[5])
        mount = CB.chain(tf, 'camera_link', 'base_footprint')
        x_cam = float(mount[0, 3])
        configs = {'nominal_measured_0.19_pitch0': (0.19, 0.0, 0.0)}
        e = cal.get('estimate')
        if e:
            configs['floor_fit_candidate'] = (e['height_m'], math.radians(e['pitch_down_deg']), math.radians(e['roll_deg']))
        entry = {'calib_status': cal['status'], 'calib_estimate': e, 'calib_flags': cal['flags'], 'tf': cal.get('tf'),
                 'warnings': cal['warnings'], 'depth_valid_fraction': cal.get('depth_valid_fraction_median'), 'analysis': {}}
        for cname, (h, pitch, roll) in configs.items():
            cam = G.Camera(rotation=G.optical_to_base(pitch, roll), translation=np.array([x_cam, 0.0, h]), **intr)
            p = A.Params()
            rays = cam.rays(p.stride)
            counts, states, ms, shapes, hz = Counter(), Counter(), [], Counter(), []
            cost = Counter()
            lane_counts = Counter()
            ys = A.cell_centers(p)[1]
            lane = np.abs(ys) <= 0.19
            for k, im in enumerate(depths):
                d = np.frombuffer(bytes(im.data), np.uint16).reshape(im.height, im.width) * 1e-3
                d = np.where(d > 0, d, np.nan)
                t0 = time.perf_counter()
                r = A.analyze(d, cam, p, up=np.array([0.0, 0.0, 1.0]), rays=rays)      # 평지 가정(IMU 기록 없음)
                ms.append(1000 * (time.perf_counter() - t0))
                for i, c in zip(*np.unique(r['cls'], return_counts=True)):
                    counts[A.NAMES[int(i)]] += int(c)
                for i, c in zip(*np.unique(r['cls'][:, lane], return_counts=True)):
                    lane_counts[A.NAMES[int(i)]] += int(c)
                for i, c in zip(*np.unique(r['cost'], return_counts=True)):
                    cost[int(i)] += int(c)
                states[r['summary']['state']] += 1
                shapes[r['summary'].get('shape')] += 1
                hz.append(r['summary'].get('first_hazard_x_m'))
                if k == len(depths) // 2:
                    draw(r, np.zeros_like(r['cls'], bool), p, '%s %s' % (name, cname), out / ('%s_%s.png' % (name, cname)))
            total = sum(counts.values())
            hzv = [v for v in hz if v is not None]
            entry['analysis'][cname] = {
                'frames': len(depths), 'cell_fraction': {k: round(v / total, 4) for k, v in counts.most_common()},
                'lane_cell_fraction': {k: round(v / sum(lane_counts.values()), 4) for k, v in lane_counts.most_common()},
                'cost_fraction': {{0: 'free', 100: 'lethal', -1: 'unknown'}[k]: round(v / total, 4) for k, v in cost.items()},
                'summary_states': dict(states), 'shapes': {str(k): v for k, v in shapes.items()},
                'first_hazard_x_m_median': round(float(np.median(hzv)), 3) if hzv else None, 'frames_with_lane_hazard': len(hzv),
                'analyze_ms_median': round(float(np.median(ms)), 2), 'analyze_ms_p95': round(float(np.percentile(ms, 95)), 2)}
        summary[name] = entry
    (out / 'summary.json').write_text(json.dumps(summary, indent=1, ensure_ascii=False, default=str))
    print(json.dumps(summary, indent=1, ensure_ascii=False, default=str))


if __name__ == '__main__':
    main()
