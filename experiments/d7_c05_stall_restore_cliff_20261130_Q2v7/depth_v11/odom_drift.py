#!/usr/bin/env python3
"""[Claude-05] 상자를 놓은 순간에 odom 자세를 참값에 맞추고, 관찰 시간 동안 odom 위치가 참값에서 얼마나 벌어지는지(읽기만).
local costmap의 표시는 odom 좌표에 남으므로 이 값만큼 로봇이 보는 장애물 위치가 실제와 어긋날 수 있다.
사용: python3 odom_drift.py runs/<id> [...]"""
import json
import math
import sys
from pathlib import Path

import numpy as np

for run in map(Path, sys.argv[1:]):
    if not (run / 'obstacle.json').is_file():
        continue
    gt = np.array([[float(v) for v in l.split(',')] for l in (run / 'gt.csv').read_text().split()])
    for box in json.load(open(run / 'obstacle.json'))['boxes']:
        ref, errors = None, []
        for k, f in enumerate(sorted(run.glob('grids_box%d_*.npz' % box['n']), key=lambda p: int(p.stem.rsplit('_', 1)[1]))[:len(box['watch'])]):
            z = np.load(f)
            px, py, pa = z['pose']
            tx, ty, yaw = z['map_odom']
            c, s = math.cos(yaw), math.sin(yaw)
            o = (c * (px - tx) + s * (py - ty), -s * (px - tx) + c * (py - ty), pa - yaw)
            t = box['watch'][k]['t']
            g = gt[min(np.searchsorted(gt[:, 0], box['t'] + t), len(gt) - 1)][1:4]
            if ref is None:
                ref = (o, g)
                continue
            rot = ref[1][2] - ref[0][2]                     # odom -> 참값 좌표의 회전
            dx, dy = o[0] - ref[0][0], o[1] - ref[0][1]
            ex = ref[1][0] + math.cos(rot) * dx - math.sin(rot) * dy - g[0]
            ey = ref[1][1] + math.sin(rot) * dx + math.cos(rot) * dy - g[1]
            errors.append((math.hypot(ex, ey), t))
        if errors:
            worst = max(errors)
            early = max((e for e, t in errors if t <= 20), default=0.0)
            print(run.name[:36].ljust(36), 'box', box['n'], 'drift_max %.3f m at %.0f s' % worst, '| within 20 s %.3f' % early,
                  '| sep', None if box.get('min_footprint_separation_m') is None else round(box['min_footprint_separation_m'], 3),
                  'away_s', None if box.get('seconds_until_1m_away') is None else round(box['seconds_until_1m_away'], 1))
