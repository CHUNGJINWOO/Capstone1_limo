#!/usr/bin/env python3
"""[d49 A1] 단차 띠(지도 x −1.5..−0.5)를 서쪽에서 동쪽으로 보는 장면의 바닥 높이를 '지도 x × 관측 거리'로 나눠 본다.

같은 지도 x 가 거리마다 다른 높이로 나오면 지형이 아니라 관측 오차이고, 거리와 무관하게 오른 높이는 지형(또는 물체)이다.
보정 방식 세 가지를 나란히 낸다: tf(장착값만) · imu(중력 보정) · plane(그 장의 가까운 바닥 평면에서의 높이).

사용: /usr/bin/python3 -s -B band_profile.py west2 <출력 json(새)>
"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'terrain'))
import data as D  # noqa: E402

XB = [-4.0, -3.0, -2.5, -2.0, -1.5, -1.25, -1.0, -0.5, 0.0]
RB = [0.45, 0.85, 1.1, 1.4, 1.8, 2.8]


def main(name, out):
    if Path(out).exists():
        sys.exit('출력이 이미 있음')
    rec = D.Recording(name)
    rows, used, attitude = [], 0, []
    for i, t in enumerate(rec.frames_t):
        m = rec.map_pose(t)
        if m is None:
            sys.exit('지도 자세가 없는 기록')
        x, y, h = m
        if not (-5.2 < x < -1.2 and abs(np.arctan2(np.sin(h), np.cos(h))) < 0.35):
            continue
        tf, imu = rec.points(i, False, max_depth=3.0), rec.points(i, True, max_depth=3.0)
        fit = D.near_plane(tf)
        if fit is None:
            continue
        used += 1
        attitude.append((fit[0][0], fit[0][2], *rec.tilt_deg(t)))
        for p, q in ((tf, imu),):
            keep = (np.abs(p[:, 1]) < 0.45) & (p[:, 2] > -0.12) & (p[:, 2] < 0.12) & (p[:, 0] > 0.3)
            p, q = p[keep], q[keep]
            c, s = np.cos(h), np.sin(h)
            wx = x + c * p[:, 0] - s * p[:, 1]
            wy = y + s * p[:, 0] + c * p[:, 1]
            r = np.hypot(p[:, 0], p[:, 1])
            plane = p[:, 2] - (p[:, 0] * fit[0][0] + p[:, 1] * fit[0][1] + fit[0][2])
            rows.append(np.c_[wx, wy, r, p[:, 2], q[:, 2], plane, np.full(len(p), i)])
    R = np.concatenate(rows)
    aisle = {'south(y<1.5)': R[:, 1] < 1.5, 'north(y>=1.5)': R[:, 1] >= 1.5}
    table = []
    for aname, am in aisle.items():
        for xl, xh in zip(XB[:-1], XB[1:]):
            for rl, rh in zip(RB[:-1], RB[1:]):
                s = am & (R[:, 0] >= xl) & (R[:, 0] < xh) & (R[:, 2] >= rl) & (R[:, 2] < rh)
                frames = len(np.unique(R[s, 6])) if s.any() else 0
                if s.sum() < 300 or frames < 3:
                    continue
                med = lambda col: round(float(np.median(R[s, col])) * 1000, 1)
                table.append({'aisle': aname, 'map_x': [xl, xh], 'range_m': [rl, rh], 'points': int(s.sum()), 'frames': frames,
                              'z_tf_mm': med(3), 'z_imu_mm': med(4), 'z_plane_mm': med(5),
                              'over25_tf_pct': round(100 * float((R[s, 3] > 0.025).mean()), 1),
                              'z_tf_p90_mm': round(float(np.percentile(R[s, 3], 90)) * 1000, 1)})
    A = np.array(attitude)
    summary = {'recording': name, 'frames_used': used,
               'near_plane_slope_deg_p10_50_90': np.degrees(np.arctan(np.percentile(A[:, 0], [10, 50, 90]))).round(2).tolist(),
               'imu_pitch_deg_p10_50_90': np.percentile(A[:, 2], [10, 50, 90]).round(2).tolist(), 'table': table}
    Path(out).write_text(json.dumps(summary, ensure_ascii=False, indent=1))
    print(used, summary['near_plane_slope_deg_p10_50_90'], summary['imu_pitch_deg_p10_50_90'])
    print('aisle x range pts fr  z_tf z_imu z_plane >25mm% p90')
    for r in table:
        print(r['aisle'][:5], r['map_x'], r['range_m'], r['points'], r['frames'], r['z_tf_mm'], r['z_imu_mm'], r['z_plane_mm'],
              r['over25_tf_pct'], r['z_tf_p90_mm'])


if __name__ == '__main__':
    main(*sys.argv[1:])
