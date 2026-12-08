#!/usr/bin/env python3
"""[Claude-05] 저장한 local costmap에서 로봇 중심↔가장 가까운 점유 칸 거리, 점유 칸의 상자 밖 퍼짐(읽기만). 사용: runs/<id> <n>"""
import json
import math
import sys
from pathlib import Path

import numpy as np

run, n = Path(sys.argv[1]), int(sys.argv[2])
box = next(b for b in json.load(open(run / 'obstacle.json'))['boxes'] if b['n'] == n) if (run / 'obstacle.json').is_file() else None
files = sorted(run.glob('grids_box%d_*.npz' % n))
if box is None:
    sys.exit('obstacle.json 없음(실행 중)')
bx, by = box['xy']
for k, f in enumerate(files):
    z = np.load(f)
    if 'local' not in z or 'map_odom' not in z:
        continue
    tx, ty, yaw = z['map_odom']
    c, s = math.cos(yaw), math.sin(yaw)
    px, py, pa = z['pose']
    rot = np.array([[c, -s], [s, c]])                             # 저장값은 map←odom: p_map = rot p_odom + t
    robot = rot.T @ np.array([px - tx, py - ty])
    res, ox, oy = z['local_info']
    jj, ii = np.nonzero(z['local'] == 100)
    p = np.stack([ox + (ii + .5) * res, oy + (jj + .5) * res], 1)
    if not len(p):
        print(k, 'no lethal'); continue
    dr = np.hypot(*(p - robot).T)
    back = p @ rot.T + [tx, ty]                                    # odom → map
    sd = np.hypot(np.maximum(np.abs(back[:, 0] - bx) - .15, 0), np.maximum(np.abs(back[:, 1] - by) - .15, 0))
    near = sd < 0.4
    i = int(np.argmin(dr))
    rob_cost = z['local'][int((robot[1] - oy) / res), int((robot[0] - ox) / res)]
    print(k, 'robot-nearest_lethal %.3f (that cell box_dist %.3f)' % (dr[i], sd[i]), 'cost_at_center', int(rob_cost),
          'box_marks', int(near.sum()), 'beyond_box>0.05:', int((near & (sd > 0.05)).sum()), 'max %.3f' % (sd[near].max() if near.any() else -1))
