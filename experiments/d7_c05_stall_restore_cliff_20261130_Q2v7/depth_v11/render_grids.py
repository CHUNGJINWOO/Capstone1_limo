#!/usr/bin/env python3
"""[Claude-05] 상자 관찰 표본 하나의 local·global costmap과 로봇 원(0.19 m)을 PNG로 그린다(읽기만). 사용: python3 -s render_grids.py runs/<id> <표본번호> <out.png>"""
import math
import sys
from pathlib import Path

import cv2
import numpy as np

run, k, out = Path(sys.argv[1]), int(sys.argv[2]), sys.argv[3]
f = sorted(run.glob('grids_box1_*.npz'), key=lambda p: int(p.stem.rsplit('_', 1)[1]))[k]
z = np.load(f)
px, py, pa = z['pose']
tx, ty, yaw = z['map_odom']
c, s = math.cos(yaw), math.sin(yaw)
od = (c * (px - tx) + s * (py - ty), -s * (px - tx) + c * (py - ty), pa - yaw)
panels = []
for name, (x, y, a) in (('local', od), ('global', (px, py, pa))):
    g = z[name].astype(int)
    res, ox, oy = z[name + '_info']
    img = cv2.cvtColor(np.where(g < 0, 128, 255 - np.clip(g, 0, 100) * 2).astype(np.uint8), cv2.COLOR_GRAY2BGR)
    img[g == 100] = (0, 0, 0)
    img[g == 99] = (200, 0, 200)
    sc = 6
    big = cv2.resize(img, None, fx=sc, fy=sc, interpolation=cv2.INTER_NEAREST)
    cx, cy, half = int((x - ox) / res * sc), int((y - oy) / res * sc), int(1.2 / res) * sc
    cv2.circle(big, (cx, cy), int(0.19 / res * sc), (0, 0, 255), 1)
    cv2.arrowedLine(big, (cx, cy), (int(cx + 0.4 / res * sc * math.cos(a)), int(cy + 0.4 / res * sc * math.sin(a))), (0, 0, 255), 2)
    pad = cv2.copyMakeBorder(big, half, half, half, half, cv2.BORDER_CONSTANT, value=(60, 60, 60))
    crop = cv2.flip(pad[cy:cy + 2 * half, cx:cx + 2 * half], 0)
    cv2.putText(crop, name, (5, 20), 0, 0.6, (0, 128, 0), 2)
    panels.append(crop)
cv2.imwrite(out, np.hstack([panels[0], np.full((panels[0].shape[0], 6, 3), (0, 128, 0), np.uint8), panels[1]]))
print(f.name, np.round(od, 2))
