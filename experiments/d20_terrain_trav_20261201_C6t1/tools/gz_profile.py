#!/usr/bin/env python3
"""저장한 Gazebo 캡처에 형상 구분(profile_shape)을 적용. 사용: python3 -B tools/gz_profile.py <캡처 run_id> <출력 run_id>"""
import json, math, sys
from collections import Counter
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'terrain')); sys.path.insert(0, str(ROOT / 'tools'))
import analyze as A, geometry as G, profile_shape as S, gz_scenes as Z      # noqa: E402
cap = ROOT / 'runs' / sys.argv[1] / 'cap'
out = ROOT / 'runs' / sys.argv[2]; out.mkdir(exist_ok=False)
intr = dict(width=640, height=400, fx=320 / math.tan(Z.HFOV / 2), fy=320 / math.tan(Z.HFOV / 2), cx=320.0, cy=200.0)
cam = G.Camera(rotation=G.optical_to_base(Z.PITCH), translation=np.array([Z.CAM_X, 0.0, Z.H]), **intr)
res = {}
for name in Z.scenes():
    f = cap / (name + '.npz')
    if not f.exists():
        continue
    z = np.load(f); est = G.GravityEstimator(max_gap_s=0.2); up = None
    for row in z['imu']:
        u = est.update(row[0], row[1:4], row[4:7]); up = u if u is not None else up
    c = Counter()
    for d in z['depth']:
        d = np.where(np.isfinite(d), d, np.nan).astype(float)
        c[S.classify(A.analyze(d, cam, A.Params(), up=up))['shape']] += 1
    res[name] = dict(c)
    print(name, dict(c))
(out / 'results.json').write_text(json.dumps(res, indent=1))
