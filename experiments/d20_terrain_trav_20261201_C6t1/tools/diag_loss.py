#!/usr/bin/env python3
"""안전 칸이 FREE에서 빠진 이유 분해(합성). 사용: python3 -B tools/diag_loss.py"""
import sys
from collections import Counter
from dataclasses import replace
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'terrain')); sys.path.insert(1, str(ROOT / 'tools'))
import numpy as np
import analyze as A, geometry as G, synth      # noqa: E402
import run_synth as R                          # noqa: E402
cam = G.default_camera(0.185, 0.04)
S = synth.scenes()
for name in ('flat', 'noise_2pct', 'drop_30', 'stairs_down_10_30', 'box_05', 'hole', 'hole_small', 'box_02'):
    sc = S[name]
    depth, up, frame = synth.render(sc['f'], cam, noise=sc.get('noise', 0.003), dropout=sc.get('dropout', 0.02))
    base = A.Params(surface_check=False, near_gate=False, range_unc_deg=0.0)
    print('==', name)
    for label, p in (('none', base), ('surface', replace(base, surface_check=True)), ('+gate', replace(base, surface_check=True, near_gate=True)), ('all', A.Params())):
        r = A.analyze(depth, cam, p, up=up)
        hz = R.ground_truth(sc, frame, p); m = R.metrics(r, hz, sc, p)
        safe = ~hz & (r['cls'] != A.BLIND)
        c = Counter(A.NAMES[int(v)] for v in r['cls'][safe])
        print('  %-8s fs %d detect %s safe_free %s false_alarm %s' % (label, m['false_safe_cells'], m['detect'], m['safe_free'], m['false_alarm']), dict(c) if label in ('surface',) else '')
