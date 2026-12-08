#!/usr/bin/env python3
"""실차 정지 기록(참 이동 0으로 가정)에서 VO의 거짓 이동·표류·lost. 사용(ROS source 뒤): python3 -s -B tools/run_static.py <run_id>

정지의 독립 확인: LiDAR 거리 변화와 영상 광류. odom은 참고만 한다."""
import json
import math
import sys

import cv2
import numpy as np

from common import ROOT, load, mount_from_floor
import rgbd_vo as V


def pct(v, q=(50, 95, 100)):
    v = np.asarray(v, float)
    return None if len(v) == 0 else [round(float(x), 5) for x in np.percentile(v, q)]


def main():
    out = ROOT / 'runs' / sys.argv[1]
    out.mkdir(exist_ok=False)
    frames, K, T_tf, extra = load()
    rep = {'pairs': len(frames), 'skipped_pairs': extra['skipped_pairs'], 'duration_s': round(frames[-1]['t'] - frames[0]['t'], 2),
           'color_depth_dt_ms_abs_p50_p95_max': pct([abs(f['dt_ms']) for f in frames])}
    # 정지 확인
    s0 = extra['scans'][0]
    d = []
    for _, r, lo, hi in extra['scans'][1:]:
        n = min(len(r), len(s0[1]))                     # 스캔마다 광선 수가 244~245로 다르다
        r, ref = r[:n], s0[1][:n]
        ok = np.isfinite(r) & np.isfinite(ref) & (r > lo) & (r < hi) & (ref > lo) & (ref < hi)
        d.append(np.median(r[ok] - ref[ok]))
    rep['lidar_median_range_change_m_vs_first_p50_p95_max_abs'] = pct(np.abs(d))
    c = cv2.goodFeaturesToTrack(frames[0]['gray'], 500, 0.01, 7)
    flow = []
    for f in frames[1::20]:
        q, st, _ = cv2.calcOpticalFlowPyrLK(frames[0]['gray'], f['gray'], c, None, winSize=(21, 21), maxLevel=3)
        flow.append(float(np.median(np.linalg.norm((q - c).reshape(-1, 2)[st.ravel() == 1], axis=1))))
    rep['image_median_flow_px_vs_first_max'] = round(max(flow), 3)
    for method, masked in (('lk', True), ('orb', True), ('lk', False)):
        for mount_name, T in (('tf', T_tf), ('floor', mount_from_floor())):
            p = V.Params(method=method, depth_mask=masked)
            feats = [V.Frame(f['gray'], f['depth'], K, p) for f in frames]
            e = {'detected_p50': float(np.median([x.n_detected for x in feats])),
                 'with_depth_min_p50_max': [int(v) for v in np.percentile([x.n_with_depth for x in feats], [0, 50, 100])]}
            # 프레임-프레임(누적 표류)과 기준 고정(첫 장)
            for mode in ('frame_to_frame', 'to_first', 'lag_0.5s', 'lag_1s', 'lag_2s'):
                lag = {'lag_0.5s': 10, 'lag_1s': 20, 'lag_2s': 40}.get(mode)
                res, acc = [], np.eye(4)
                for i in range(1, len(frames)):
                    j = i - 1 if mode == 'frame_to_frame' else 0 if mode == 'to_first' else i - lag
                    if j < 0:
                        continue
                    r = V.estimate(feats[j], feats[i], T, p)
                    res.append(r)
                    if mode == 'frame_to_frame' and not r['lost']:
                        acc = acc @ V.base_pose(r['planar']['x'], r['planar']['y'], r['planar']['yaw'])
                good = [r for r in res if not r['lost']]
                reasons = {}
                for r in res:
                    reasons[r['reason']] = reasons.get(r['reason'], 0) + 1
                m = {'n': len(res), 'lost_fraction': round(1 - len(good) / len(res), 4), 'reasons': reasons,
                     'matches_p50': float(np.median([r['matches'] for r in res])), 'inliers_p5_p50': pct([r['inliers'] for r in res], (5, 50)),
                     'rmse_px_p50_p95': pct([r['planar']['rmse_px'] for r in good], (50, 95))}
                for key in ('planar', 'motion6'):
                    m[key + '_trans_mm_p50_p95_max'] = pct([1000 * math.hypot(r[key]['x'], r[key]['y']) for r in good])
                    m[key + '_yaw_deg_p50_p95_max'] = pct([abs(math.degrees(r[key]['yaw'])) for r in good])
                if mode == 'frame_to_frame':
                    m['accumulated_drift_mm'] = round(1000 * float(np.hypot(acc[0, 3], acc[1, 3])), 3)
                    m['accumulated_yaw_deg'] = round(math.degrees(math.atan2(acc[1, 0], acc[0, 0])), 4)
                e[mode] = m
            for mode, lag in (('rot_frame_to_frame', 1), ('rot_lag_1s', 20), ('rot_to_first', 0)):
                res, acc = [], 0.0
                for i in range(1, len(frames)):
                    j = 0 if lag == 0 else i - lag
                    if j < 0:
                        continue
                    r = V.estimate_rotation(feats[j], feats[i], T, p)
                    res.append(r)
                    if lag == 1 and not r['lost']:
                        acc += r['yaw']
                good = [r for r in res if not r['lost']]
                e[mode] = {'n': len(res), 'lost_fraction': round(1 - len(good) / len(res), 4), 'inliers_p5_p50': pct([r['inliers'] for r in res], (5, 50)),
                           'yaw_deg_p50_p95_max': pct([abs(math.degrees(r['yaw'])) for r in good])}
                if lag == 1:
                    e[mode]['accumulated_yaw_deg'] = round(math.degrees(acc), 4)
            rep['%s%s_%s' % (method, '' if masked else '_nomask', mount_name)] = e
            print(method, masked, mount_name, 'done', flush=True)
    (out / 'results.json').write_text(json.dumps(rep, indent=1))
    cv2.imwrite(str(out / 'frame0_gray.png'), frames[0]['gray'])
    dm = np.where(np.isfinite(frames[0]['depth']), 255, 0).astype(np.uint8)
    vis = cv2.cvtColor(frames[0]['gray'], cv2.COLOR_GRAY2BGR)
    vis[dm == 0] = (vis[dm == 0] * 0.4).astype(np.uint8)
    f0 = V.Frame(frames[0]['gray'], frames[0]['depth'], K, V.Params())
    for u, v in f0.uv:
        cv2.circle(vis, (int(u), int(v)), 2, (0, 255, 0), -1)
    cv2.imwrite(str(out / 'frame0_features.png'), vis)
    print(json.dumps({k: v for k, v in rep.items() if not isinstance(v, dict)}, indent=1))


if __name__ == '__main__':
    main()
