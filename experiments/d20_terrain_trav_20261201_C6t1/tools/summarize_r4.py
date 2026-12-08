#!/usr/bin/env python3
"""r4_below 결과를 구멍 거리·길이별로 묶고, 보이는 깊이의 기하 추정(H·L/D)과 늘어난 오표시의 위치를 본다. 사용(ROS source 뒤): python3 -s -B tools/summarize_r4.py <결과 run_id> <새 run_id>"""
import json, sys
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools')); sys.path.insert(1, str(ROOT / 'terrain'))
import eval_r4_below as E                        # noqa: E402
import synth, run_synth as R                     # noqa: E402,E401
out = ROOT / 'runs' / sys.argv[2]; out.mkdir(exist_ok=False)
rows = [r for r in json.loads((ROOT / 'runs' / sys.argv[1] / 'rows.json').read_text()) if r['kind'] == 'holdout_hole']
cam = E.CAM
H, xc = float(cam.translation[2]), float(cam.translation[0])
spec = {n: s for k, n, s in E.cases() if k == 'holdout_hole'}
table = {}
for r in rows:
    s = spec[r['name']]
    g = table.setdefault((s['x0'], s['length']), dict(n=0, hazard=0, r3_fs=0, r4_fs=0, r3_cases_any_hit=0, r4_cases_any_hit=0))
    g['n'] += 1; g['hazard'] += r['r3']['hazard']; g['r3_fs'] += r['r3']['false_safe']; g['r4_fs'] += r['r4']['false_safe']
    g['r3_cases_any_hit'] += r['r3']['hazard_lethal'] > 0; g['r4_cases_any_hit'] += r['r4']['hazard_lethal'] > 0
res = []
print('카메라 높이 %.3f m, x %.3f m' % (H, xc))
print('x0    L     보이는깊이(추정) | 위험칸 | 위험→안전 r3→r4 | 위험을 한 칸이라도 표시한 조건 r3→r4 (/%d)' % rows.__len__().__floordiv__(20))
for (x0, L), g in sorted(table.items()):
    d = H * L / (x0 - xc)
    res.append(dict(x0=x0, length=L, visible_depth_m=round(d, 4), **g))
    print('%.2f  %.2f  %.3f | %4d | %4d → %4d | %2d → %2d (/%d)' % (x0, L, d, g['hazard'], g['r3_fs'], g['r4_fs'], g['r3_cases_any_hit'], g['r4_cases_any_hit'], g['n']))
for lo, hi in ((0, 0.015), (0.015, 0.025), (0.025, 9)):
    sel = [x for x in res if lo <= x['visible_depth_m'] < hi]
    print('보이는 깊이 [%.3f, %.3f): 조건 %d, 위험→안전 r3 %d → r4 %d / 위험칸 %d' % (lo, hi, sum(x['n'] for x in sel), sum(x['r3_fs'] for x in sel), sum(x['r4_fs'] for x in sel), sum(x['hazard'] for x in sel)))
# 늘어난 오표시의 위치: 구멍 직사각형에서의 거리
worse = [r['name'] for r in rows if r['r4']['false_alarm'] > r['r3']['false_alarm']]
dist = []
for name in worse:
    s = spec[name]
    x0, L, W, y0 = s['x0'], s['length'], s['width'], s['y0']
    f = lambda x, y: np.where((x > x0) & (x < x0 + L) & (np.abs(y - y0) < W / 2), -0.15, 0.0)
    depth, up, frame = synth.render(f, cam, noise=s['noise'], dropout=0.02, seed=s['seed'])
    c = {}
    for tag, A in E.V.items():
        p = A.Params(); c[tag] = A.analyze(depth, cam, p, up=up)['cost']
    hz = R.ground_truth(dict(f=f, safe=synth.flat), frame, E.V['r3'].Params())
    xs, ys = E.V['r3'].cell_centers(E.V['r3'].Params())
    new = (c['r4'] == E.V['r4'].LETHAL) & (c['r3'] != E.V['r3'].LETHAL) & ~hz
    for i, j in zip(*np.nonzero(new)):
        dx = max(x0 - xs[i], 0, xs[i] - (x0 + L)); dy = max(abs(ys[j] - y0) - W / 2, 0)
        dist.append(float(np.hypot(dx, dy)))
dist = np.array(dist)
print('늘어난 오표시: 조건 %d, 칸 %d, 구멍 가장자리까지 거리 중앙값 %.3f m, 최대 %.3f m' % (len(worse), len(dist), np.median(dist) if len(dist) else -1, dist.max() if len(dist) else -1))
(out / 'summary.json').write_text(json.dumps(dict(table=res, new_false_alarm=dict(cases=len(worse), cells=len(dist), max_dist_m=float(dist.max()) if len(dist) else None, median_dist_m=float(np.median(dist)) if len(dist) else None)), indent=1))
