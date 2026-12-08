#!/usr/bin/env python3
"""벡터화한 표면 검증이 반복문 구현(terrain_r3_loop)과 같은 결과를 내는지. 사용: python3 -B tools/equiv_r3.py"""
import importlib.util, math, sys, time
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'terrain')); sys.path.insert(1, str(ROOT / 'tools'))
import analyze as A, geometry as G, synth      # noqa: E402
spec = importlib.util.spec_from_file_location('analyze_loop', ROOT / 'terrain_r3_loop' / 'analyze.py')
L = importlib.util.module_from_spec(spec); sys.modules['analyze_loop'] = L; spec.loader.exec_module(L)
cam = G.default_camera(0.185, 0.04)
S = synth.scenes()
frames = diff_frames = diff_cells = 0
ta, tb = [], []
for name, sc in S.items():
    for seed, dp in ((0, 0.0), (1, 0.0), (0, 2.0)):
        true = G.default_camera(0.185, 0.04 + math.radians(dp))
        d, up, _ = synth.render(sc['f'], true, noise=sc.get('noise', 0.003), dropout=sc.get('dropout', 0.02),
                                invalid_region=sc.get('invalid_region'), seed=seed)
        t = time.perf_counter(); a = A.analyze(d, cam, A.Params(), up=up); ta.append(time.perf_counter() - t)
        t = time.perf_counter(); b = L.analyze(d, cam, L.Params(), up=up); tb.append(time.perf_counter() - t)
        n = int((a['cls'] != b['cls']).sum() + (a['cost'] != b['cost']).sum())
        frames += 1; diff_frames += n > 0; diff_cells += n
        if n:
            print('DIFF', name, seed, dp, n)
print('frames', frames, 'diff_frames', diff_frames, 'diff_cells', diff_cells)
print('ms median vectorised %.1f loop %.1f' % (1000 * np.median(ta), 1000 * np.median(tb)))
