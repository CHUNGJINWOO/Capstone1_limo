#!/usr/bin/env python3
"""[Claude-06] 실기록에서 ICP 프레임 속력 >0.5 m/s의 상황(원인 분류용). base와 combo. 읽기 전용.
사용(저장소 루트): python3 -s -B <이 파일> <새 결과.json>"""
import json, math, sys
from pathlib import Path
from types import SimpleNamespace
import numpy as np
sys.path.insert(0, 'experiments/d25_icp_ekf_20261201_C6i1/icp'); sys.path.insert(0, 'experiments/d22_rgbd_vo_20261201_C6v1/ekf_slip/tools')
import data, icp_lib as L, eval_real as E


def segment(scans, odom, group):
    t = np.array([s.t for s in scans])
    if group != 'still' and len(odom):
        mv = odom[(np.abs(odom[:, 1]) > 0.02) | (np.abs(odom[:, 2]) > 0.05), 0]
        i, j = np.searchsorted(t, (mv[0] - 20, mv[-1] + 20)); return scans[i:min(j, i + 4500)]
    return scans[:1500]


def main():
    out = Path(sys.argv[1]); res = []
    for group, path in E.BAGS:
        scans, imu, odom, _ = data.load(path)
        scans = segment(scans, odom, group)
        for v in ('base', 'combo'):
            o = L.Odom(**L.VARIANTS[v], with_quality=True); prev = None
            for k, s in enumerate(scans):
                dg = data.gyro_between(imu, prev, s.t) if (prev is not None and o.gyro) else None
                kf_before = o.kf
                r = o.step(s.t, s, dg); pt, prev = prev, s.t
                if r is None or k == 0 or not 0.005 < r.get('dt', 0) <= 0.5:
                    continue
                sp = math.hypot(r['dx'], r['dy']) / r['dt']
                if sp <= 0.5:
                    continue
                wv = ww = gz = None
                if len(odom):
                    i, j = np.searchsorted(odom[:, 0], (s.t - 0.3, s.t + 0.05))
                    if j > i: wv, ww = float(np.abs(odom[i:j, 1]).max()), float(np.abs(odom[i:j, 2]).max())
                if len(imu):
                    i, j = np.searchsorted(imu[:, 0], (s.t - 0.15, s.t + 0.05))
                    if j > i: gz = float(imu[i:j, 1].mean())
                pts = L.base_points(SimpleNamespace(laser_x_offset=0.103), s)
                prs = scans[k - 1]; pp = L.base_points(SimpleNamespace(laser_x_offset=0.103), prs)
                near = float(np.mean(np.hypot(pts[:, 0] - 0.103, pts[:, 1]) < 0.4)) if len(pts) else None
                n = min(len(prs.ranges), len(s.ranges)); a, b = np.asarray(prs.ranges[:n], float), np.asarray(s.ranges[:n], float)
                ok = np.isfinite(a) & np.isfinite(b) & (a > 0.15) & (b > 0.15) & (a < 9.5) & (b < 9.5)
                changed = float(np.mean(np.abs(a[ok] - b[ok]) > 0.15)) if ok.sum() > 20 else None
                q = r['q'] or {}
                res.append(dict(bag=path[-48:], v=v, k=k, speed=sp, rot=r['da'] / r['dt'], dt=r['dt'], scan_gap=s.t - prs.t, npts=len(pts), nprev=len(pp), near=near, scan_changed=changed,
                                wheel=wv, wheel_w=ww, gyro=gz, ratio=q.get('ratio'), res_p90=q.get('res_p90'), fwd=q.get('fwd_se2'),
                                kf_switched=o.kf is not kf_before, raw_pose_step=math.hypot(r['dx'], r['dy'])))
    out.write_text(json.dumps(res))
    import collections
    for v in ('base', 'combo'):
        g = [x for x in res if x['v'] == v]
        f = lambda key, cond: sum(1 for x in g if x[key] is not None and cond(x[key]))
        print('== %s: >0.5 m/s %d건' % (v, len(g)))
        print('  바퀴 |v|<0.02·|w|<0.05(정지) %d, 회전 |gyro|>0.2 %d, 스캔 간격>0.15 s %d, 점 <100 %d' % (
            sum(1 for x in g if x['wheel'] is not None and x['wheel'] < 0.02 and x['wheel_w'] < 0.05), f('gyro', lambda a: abs(a) > 0.2), f('scan_gap', lambda a: a > 0.15), f('npts', lambda a: a < 100)))
        for key in ('scan_changed', 'near', 'ratio', 'res_p90', 'fwd', 'npts'):
            a = [x[key] for x in g if x[key] is not None]
            if a: print('  %-12s p10 %.3f p50 %.3f p90 %.3f' % (key, *np.percentile(a, [10, 50, 90])))
        print('  속력 p50 %.2f p90 %.2f max %.2f | 회전속력 p50 %.2f' % (*np.percentile([x['speed'] for x in g], [50, 90, 100]), np.median([abs(x['rot']) for x in g])))
        print('  연속 프레임 묶음:', collections.Counter(sum(1 for y in g if y['bag'] == x['bag'] and abs(y['k'] - x['k']) <= 2) for x in g).most_common(5))
        print('  기록별:', collections.Counter(x['bag'][-30:] for x in g).most_common(6))
    # 비교 기준: 전체 프레임의 scan_changed


main()
