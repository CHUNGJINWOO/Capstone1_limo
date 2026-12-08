#!/usr/bin/env python3
"""[Claude-05] 상자를 놓은 뒤 매 표본의 로봇 중심↔가장 가까운 점유 칸 거리(지역·전역)와 로봇 이동(읽기만). 사용: runs/<id> <n> [간격]"""
import math
import sys
from pathlib import Path

import numpy as np

run, n, step = Path(sys.argv[1]), int(sys.argv[2]), int(sys.argv[3]) if len(sys.argv) > 3 else 2


def nearest(z, name, xy):
    if name not in z:
        return None
    res, ox, oy = z[name + '_info']
    jj, ii = np.nonzero(z[name] == 100)
    if not len(ii):
        return None
    cost = z[name][min(max(int((xy[1] - oy) / res), 0), z[name].shape[0] - 1), min(max(int((xy[0] - ox) / res), 0), z[name].shape[1] - 1)]
    return round(float(np.hypot(ox + (ii + .5) * res - xy[0], oy + (jj + .5) * res - xy[1]).min()), 3), int(cost)


print('k  pose(map)  local(dist,cost)  global(dist,cost)')
for k, f in enumerate(sorted(run.glob('grids_box%d_*.npz' % n), key=lambda p: int(p.stem.rsplit('_', 1)[1]))):
    if k % step:
        continue
    z = np.load(f)
    px, py, pa = z['pose']
    tx, ty, yaw = z['map_odom']
    c, s = math.cos(yaw), math.sin(yaw)
    odom = (c * (px - tx) + s * (py - ty), -s * (px - tx) + c * (py - ty))
    print(k, np.round(z['pose'], 2), nearest(z, 'local', odom), nearest(z, 'global', (px, py)))
