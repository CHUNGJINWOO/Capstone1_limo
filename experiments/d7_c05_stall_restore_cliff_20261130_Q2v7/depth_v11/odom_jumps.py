#!/usr/bin/env python3
"""[Claude-05] 실행 전체에서 위치 추정이 1초에 참값보다 크게 움직인 횟수(읽기만). 상자 관찰 표본(grids_box*)만 쓴다.
사용: python3 odom_jumps.py runs/<id> [...]"""
import json
import math
import sys
from pathlib import Path

import numpy as np

for run in map(Path, sys.argv[1:]):
    if not (run / 'obstacle.json').is_file():
        continue
    gt = np.array([[float(v) for v in l.split(',')] for l in (run / 'gt.csv').read_text().split()])
    errors = []
    for box in json.load(open(run / 'obstacle.json'))['boxes']:
        prev = None
        for k, f in enumerate(sorted(run.glob('grids_box%d_*.npz' % box['n']), key=lambda p: int(p.stem.rsplit('_', 1)[1]))[:len(box['watch'])]):
            z = np.load(f)
            px, py, _ = z['pose']
            tx, ty, yaw = z['map_odom']
            c, s = math.cos(yaw), math.sin(yaw)
            od = (c * (px - tx) + s * (py - ty), -s * (px - tx) + c * (py - ty))
            g = gt[min(np.searchsorted(gt[:, 0], box['t'] + box['watch'][k]['t']), len(gt) - 1)]
            if prev is not None:
                errors.append(math.hypot(od[0] - prev[0][0], od[1] - prev[0][1]) - math.hypot(g[1] - prev[1][1], g[2] - prev[1][2]))
            prev = (od, g)
    e = np.array(errors)
    if len(e):
        print(run.name[:34].ljust(34), 'samples', len(e), 'excess>0.08m', int((e > 0.08).sum()), 'max_excess', round(float(e.max()), 3))
