#!/usr/bin/env python3
"""[Claude-05] 상자 뒤 매 표본: 지역 costmap의 로봇 중심↔가장 가까운 점유 칸(거리·로봇 기준 방위), 명령, 이동(odom/참값). 읽기만.
사용: python3 approach.py runs/<id> <상자번호> [간격]"""
import json
import math
import sys
from pathlib import Path

import numpy as np

run, n, step = Path(sys.argv[1]), int(sys.argv[2]), int(sys.argv[3]) if len(sys.argv) > 3 else 1
box = next(b for b in json.load(open(run / 'obstacle.json'))['boxes'] if b['n'] == n)
read = lambda name: np.array([[float(v) for v in l.split(',')] for l in (run / (name + '.csv')).read_text().split()])
gt, cmd = read('gt'), read('locked')
prev = None
print('t  dist  bearing  cmd(v,w)  moved_odom moved_truth  odom_pose  global_dist')
for k, f in enumerate(sorted(run.glob('grids_box%d_*.npz' % n), key=lambda p: int(p.stem.rsplit('_', 1)[1]))):
    z = np.load(f)
    px, py, pa = z['pose']
    tx, ty, yaw = z['map_odom']
    c, s = math.cos(yaw), math.sin(yaw)
    od = (c * (px - tx) + s * (py - ty), -s * (px - tx) + c * (py - ty), pa - yaw)
    if k >= len(box['watch']):
        break
    t = box['watch'][k]['t']
    g = gt[min(np.searchsorted(gt[:, 0], box['t'] + t), len(gt) - 1)]
    out = {}
    for name, (x, y, a) in (('local', od), ('global', (px, py, pa))):
        res, gx, gy = z[name + '_info']
        jj, ii = np.nonzero(z[name] == 100)
        if len(ii):
            dx, dy = gx + (ii + .5) * res - x, gy + (jj + .5) * res - y
            d = np.hypot(dx, dy)
            m = d.argmin()
            br = math.atan2(dy[m], dx[m]) - a
            out[name] = (round(float(d[m]), 3), round(math.degrees(math.atan2(math.sin(br), math.cos(br)))))
    seg = cmd[(cmd[:, 0] > box['t'] + t - 1.1) & (cmd[:, 0] <= box['t'] + t)]
    v = (round(float(seg[:, 1].mean()), 3), round(float(seg[:, 2].mean()), 2)) if len(seg) else None
    moved = None if prev is None else (round(math.hypot(od[0] - prev[0][0], od[1] - prev[0][1]), 3), round(math.hypot(g[1] - prev[1][1], g[2] - prev[1][2]), 3))
    prev = (od, g)
    if k % step == 0:
        print(t, out.get('local'), v, moved, [round(float(q), 2) for q in od], out.get('global'))
