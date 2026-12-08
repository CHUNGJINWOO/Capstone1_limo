#!/usr/bin/env python3
"""[Claude-05] 정지 표본에서 계획 경로(앞 0.5 m)의 최소 점유 칸 거리: local(odom) 대 global(map). 둘이 크게 다르면 계획기와 제어기가
서로 다른 장애물을 보고 있다(읽기만)."""
import math, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
import rpp_emulate as E
for run in map(Path, sys.argv[1:]):
    for name, k, grid, info, pose, path in E.samples([run]):
        z = np.load(run / ('grids_stall_%s.npz' % k))
        verdict = E.judge(grid, info, pose, path, 0.4, 0.785, 2.0)
        ahead = path[int(np.hypot(*path.T).argmin()):]
        ahead = ahead[np.hypot(*ahead.T) <= 0.5]
        px, py, pa = z['pose']; c, s = math.cos(pa), math.sin(pa)
        in_map = np.stack([px + c * ahead[:, 0] - s * ahead[:, 1], py + s * ahead[:, 0] + c * ahead[:, 1]], 1)
        ox, oy, oa = pose; co, so = math.cos(oa), math.sin(oa)
        in_odom = np.stack([ox + co * ahead[:, 0] - so * ahead[:, 1], oy + so * ahead[:, 0] + co * ahead[:, 1]], 1)
        out = []
        for gname, pts in (('local', in_odom), ('global', in_map)):
            res, gx, gy = z[gname + '_info']; jj, ii = np.nonzero(z[gname] == 100)
            cells = np.stack([gx + (ii + .5) * res, gy + (jj + .5) * res], 1)
            out.append(round(float(np.min(np.linalg.norm(cells[None] - pts[:, None], axis=2))), 3))
        print(run.name[:16], k, verdict.ljust(18), 'path_min_dist local %.3f global %.3f' % tuple(out))
