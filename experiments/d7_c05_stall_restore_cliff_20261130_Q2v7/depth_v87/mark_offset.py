#!/usr/bin/env python3
"""[Claude-05] 저장한 격자에서 상자에 해당하는 Depth 표시가 참값 상자에서 얼마나 밀렸는지(읽기만, sim).
참값 상자를 그 순간의 (참값 자세 ↔ costmap 좌표의 로봇 자세) 관계로 local(odom)·global(map) 좌표에 옮긴 뒤, 상자 근처(중심 0.45 m 안)
점유 칸과 비교한다. 출력: 로봇 중심→참값 상자 표면 거리, →costmap 점유 칸 최소 거리, 점유 칸 중 참값 상자(5 cm 여유) 안에 든 비율, 무게중심 어긋남.
사용: python3 -B mark_offset.py runs/<id> <상자번호>"""
import glob
import json
import math
import sys
from pathlib import Path

import numpy as np

run, n = Path(sys.argv[1]), int(sys.argv[2])
box = next(b for b in json.load(open(run / 'obstacle.json'))['boxes'] if b['n'] == n)
bx, by = box['xy']
gt = np.array([[float(v) for v in l.split(',')] for l in (run / 'gt.csv').read_text().split()])[:, :4]
files = glob.glob(str(run / ('grids_box%d_*.npz' % n))) + glob.glob(str(run / 'grids_stall_*.npz'))
rows = []
for f in files:
    z = np.load(f)
    if 'wall' in z:
        wall = float(z['wall'])
    else:
        k = int(Path(f).stem.rsplit('_', 1)[1])
        if k >= len(box['watch']):
            continue
        wall = box['t'] + box['watch'][k]['t']
    t = wall - box['t']
    if not -1 <= t <= 200 or 'map_odom' not in z:
        continue
    g = gt[min(np.searchsorted(gt[:, 0], wall), len(gt) - 1)]
    if math.hypot(g[1] - bx, g[2] - by) > 0.9:
        continue
    px, py, pa = z['pose']
    tx, ty, yaw = z['map_odom']
    c, s = math.cos(yaw), math.sin(yaw)
    poses = {'local': (c * (px - tx) + s * (py - ty), -s * (px - tx) + c * (py - ty), pa - yaw), 'global': (px, py, pa)}
    # 참값 로봇 좌표계에서의 상자 중심과 상자 축 방향
    cg, sg = math.cos(g[3]), math.sin(g[3])
    rel = (cg * (bx - g[1]) + sg * (by - g[2]), -sg * (bx - g[1]) + cg * (by - g[2]))
    surface = math.hypot(max(abs(g[1] - bx) - 0.15, 0), max(abs(g[2] - by) - 0.15, 0))
    out = {}
    for name, (x, y, a) in poses.items():
        res, gx, gy = z[name + '_info']
        jj, ii = np.nonzero(z[name] == 100)
        wx, wy = gx + (ii + .5) * res, gy + (jj + .5) * res
        ex, ey = x + math.cos(a) * rel[0] - math.sin(a) * rel[1], y + math.sin(a) * rel[0] + math.cos(a) * rel[1]
        near = np.hypot(wx - ex, wy - ey) < 0.45
        if not near.any():
            out[name] = ('no_marks_near_box', round(float(np.hypot(wx - x, wy - y).min()), 3) if len(wx) else None)
            continue
        rot = a - g[3]                      # 참값 좌표 -> 이 costmap 좌표의 회전
        dx, dy = wx[near] - ex, wy[near] - ey
        u, v = math.cos(rot) * dx + math.sin(rot) * dy, -math.sin(rot) * dx + math.cos(rot) * dy
        inside = (np.abs(u) <= 0.2) & (np.abs(v) <= 0.2)
        out[name] = (round(float(np.hypot(wx[near] - x, wy[near] - y).min()), 3), int(near.sum()), round(float(inside.mean()), 2),
                     round(float(math.hypot(u.mean(), v.mean())), 3))
    rows.append((t, surface, Path(f).stem, out))
print('t[s]  truth_center_to_box_surface  | costmap(nearest m, cells, fraction_inside_true_box, centroid_offset m)')
for t, surface, name, out in sorted(rows):
    print('%6.1f %.3f %-16s local %s global %s' % (t, surface, name, out.get('local'), out.get('global')))
