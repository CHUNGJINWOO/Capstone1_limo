#!/usr/bin/env python3
"""[Claude-05] 저장한 local costmap에서 상자 표시가 실제로 남아 있는지(좌표 변환 오차와 구분). 사용: python3 box_local.py runs/<id> <n>"""
import json
import math
import sys
from pathlib import Path

import numpy as np

run, n = Path(sys.argv[1]), int(sys.argv[2])
bx, by = next(b for b in json.load(open(run / 'obstacle.json'))['boxes'] if b['n'] == n)['xy']
print('k map_odom(x,y,yaw) | box_odom | lethal_in_box_region | lethal_within_0.6 centroid_offset_from_box')
for k, f in enumerate(sorted(run.glob('grids_box%d_*.npz' % n))[:24]):
    z = np.load(f)
    if 'local' not in z or 'map_odom' not in z:
        continue
    tx, ty, yaw = z['map_odom']                       # lookup(odom ← map): p_odom = R p_map + t
    x = tx + math.cos(yaw) * bx - math.sin(yaw) * by
    y = ty + math.sin(yaw) * bx + math.cos(yaw) * by
    res, ox, oy = z['local_info']
    jj, ii = np.nonzero(z['local'] == 100)
    p = np.stack([ox + (ii + .5) * res, oy + (jj + .5) * res], 1)
    d = p - [x, y]
    inside = int(((np.abs(d) <= 0.22).all(1)).sum())
    near = d[np.hypot(*d.T) < 0.6]
    inwin = ox <= x <= ox + z['local'].shape[1] * res and oy <= y <= oy + z['local'].shape[0] * res
    print(k, np.round(z['map_odom'], 2), np.round([x, y], 2), inside, len(near),
          None if not len(near) else np.round(near.mean(0), 2), 'in_window' if inwin else 'OUT')
