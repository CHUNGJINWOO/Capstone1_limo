#!/usr/bin/env python3
"""위험→안전 칸의 내용 진단. 사용: python3 -B tools/diag_cells.py [terrain 폴더]"""
import math, sys
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / (sys.argv[1] if len(sys.argv) > 1 else 'terrain')))
sys.path.insert(1, str(ROOT / 'tools'))
import analyze as A, geometry as G, synth      # noqa: E402
import run_synth as R                          # noqa: E402

p = A.Params()
cam = G.default_camera(0.185, 0.04)
S = synth.scenes()
xs, ys = A.cell_centers(p)
cases = [('hole', cam), ('hole_small', cam), ('box_03', cam), ('box_02', cam),
         ('stairs_down_05_30', G.default_camera(0.185, 0.04 + math.radians(2))), ('stairs_down_10_30', G.default_camera(0.185, 0.04 + math.radians(2))),
         ('drop_06', G.default_camera(0.185, 0.04 + math.radians(2)))]
for name, true_cam in cases:
    sc = S[name]
    depth, up, frame = synth.render(sc['f'], true_cam, noise=0.003, dropout=0.02)
    r = A.analyze(depth, cam, p, up=up)
    hz = R.ground_truth(sc, frame, p)
    fs = np.nonzero((r['cost'] == A.FREE) & hz)
    _, _, _, _, pts, start, cnt, _ = A.bin_points(depth, cam, p)
    print('==', name, 'pitch_err' if true_cam is not cam else '', 'false_safe', len(fs[0]))
    for i, j in list(zip(*fs))[:10]:
        k = i * len(ys) + j
        z = pts[start[k]:start[k] + cnt[k], 2]
        sub = np.linspace(-0.5, 0.5, 11)[None, :] * p.cell
        gx, gy = np.meshgrid(xs[i] + sub[0], ys[j] + sub[0])
        frac = float((np.abs(sc['f'](gx, gy)) > 0.015).mean())
        print('  x %.3f y %+.3f n %d z[min p10 med p90] %.3f %.3f %.3f %.3f ref %.3f truth_hazard_area %.2f' % (
            xs[i], ys[j], len(z), z.min(), np.percentile(z, 10), np.median(z), np.percentile(z, 90), r['ref_z'][i, j], frac))
