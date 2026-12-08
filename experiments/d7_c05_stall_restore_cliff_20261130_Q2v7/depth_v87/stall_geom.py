#!/usr/bin/env python3
"""[Claude-05] 정지 중 저장한 격자(grids_stall_*)에서 제어기·계획기가 보는 상황(읽기만, sim): 로봇–점유 칸 거리, 계획 경로의 처음 방향과
로봇 방향의 차이(0.4 m 앞 점), RPP 충돌 예측 원호 끝 점의 원(0.19 m) 둘레 안 점유 칸 수. 사용: python3 -B stall_geom.py runs/<id> [...]"""
import glob
import math
import sys
from pathlib import Path

import numpy as np

for run in map(Path, sys.argv[1:]):
    for f in sorted(glob.glob(str(run / 'grids_stall_*.npz'))):
        z = np.load(f)
        px, py, pa = z['pose']
        tx, ty, yaw = z['map_odom']
        c, s = math.cos(yaw), math.sin(yaw)
        ox, oy, oa = c * (px - tx) + s * (py - ty), -s * (px - tx) + c * (py - ty), pa - yaw
        wall = float(z['wall'])
        res, gx, gy = z['local_info']
        g = z['local']
        jj, ii = np.nonzero(g == 100)
        lx, ly = gx + (ii + .5) * res, gy + (jj + .5) * res
        d = np.hypot(lx - ox, ly - oy)
        near = None if not len(d) else (round(float(d.min()), 3), round(math.degrees(math.atan2(math.sin(math.atan2(ly[d.argmin()] - oy, lx[d.argmin()] - ox) - oa),
                                                                                              math.cos(math.atan2(ly[d.argmin()] - oy, lx[d.argmin()] - ox) - oa)))))
        head = plan_age = None
        if 'plan' in z and len(z['plan']) > 1:
            p = z['plan']
            i0 = int(np.hypot(p[:, 0] - px, p[:, 1] - py).argmin())
            ahead = next((q for q in p[i0:] if math.hypot(q[0] - px, q[1] - py) >= 0.4), p[-1])
            a = math.atan2(ahead[1] - py, ahead[0] - px) - pa
            head = round(math.degrees(math.atan2(math.sin(a), math.cos(a))))
            plan_age = round(wall - float(z['plan_meta'][1]), 1)
        arc = None
        if 'lookahead_collision_arc' in z:
            q = z['lookahead_collision_arc']
            age = round(wall - float(z['lookahead_collision_arc_meta'][1]), 1)
            if len(q):
                ex, ey = q[-1]
                dd = np.hypot(lx - ex, ly - ey)
                arc = (len(q), 'end_dist', round(float(math.hypot(ex - ox, ey - oy)), 2), 'end_nearest', None if not len(dd) else round(float(dd.min()), 3), 'age', age)
        print(run.name, Path(f).stem[-3:], 'pose', round(float(px), 2), round(float(py), 2), 'local_near(m,deg)', near, 'plan_heading_err_deg', head, 'plan_age', plan_age, 'arc', arc)
