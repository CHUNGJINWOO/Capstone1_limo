#!/usr/bin/env python3
"""[Claude-05] 정지 중 저장한 격자(grids_stall_*)에서 Humble 1.1.20 RPP의 판정을 흉내 낸다(읽기만, sim, 근사).
현재 자세 충돌, 제자리 회전 여부, 원호 충돌 예측(isCollisionImminent), '회전한 뒤 직진 원호'가 받아들여지는지를 본다.
근사: local costmap 발행값 100을 LETHAL로, 원형 footprint(0.18+0.01) 16각형 둘레를 격자에 그려 검사, 경로는 저장 시점의 /plan.
사용: python3 -B rpp_emulate.py <runs 폴더 ...>   (계획이 3 s 이내인 표본만 쓴다)"""
import glob
import math
import sys
from pathlib import Path

import numpy as np

RADIUS = 0.19
FOOT = [(math.cos(2 * math.pi * i / 16) * 0.18, math.sin(2 * math.pi * i / 16) * 0.18) for i in range(16)]
FOOT = [(x + math.copysign(0.01, x) if abs(x) > 1e-9 else x, y + math.copysign(0.01, y) if abs(y) > 1e-9 else y) for x, y in FOOT]


def collide(grid, info, x, y, th):
    res, ox, oy = info
    h, w = grid.shape
    c, s = math.cos(th), math.sin(th)
    pts = [(int((x + c * px - s * py - ox) / res), int((y + s * px + c * py - oy) / res)) for px, py in FOOT]
    for k in range(len(pts)):
        (x0, y0), (x1, y1) = pts[k], pts[(k + 1) % len(pts)]
        n = max(abs(x1 - x0), abs(y1 - y0), 1)
        for i in range(n + 1):
            cx, cy = round(x0 + (x1 - x0) * i / n), round(y0 + (y1 - y0) * i / n)
            if not (0 <= cx < w and 0 <= cy < h) or grid[cy, cx] == 100:
                return True
    return False


def carrot_of(path_local, lookahead):
    d = np.hypot(path_local[:, 0], path_local[:, 1])
    start = int(d.argmin())
    for i in range(start, len(path_local)):
        if d[i] >= lookahead:
            if i == start:
                return path_local[i]
            a, b = path_local[i - 1], path_local[i]
            lo, hi = 0.0, 1.0
            for _ in range(30):
                m = (lo + hi) / 2
                q = a + (b - a) * m
                lo, hi = (m, hi) if math.hypot(*q) < lookahead else (lo, m)
            return a + (b - a) * hi
    return path_local[-1]


def arc_ok(grid, info, pose, carrot, horizon):
    x, y, th = pose
    cx, cy = carrot
    dist = math.hypot(cx, cy)
    curv = 2 * cy / max(cx * cx + cy * cy, 1e-6)
    v = 0.15
    if abs(curv) > 1e-6 and 1 / abs(curv) < 0.6:
        v *= 1 - abs(1 / abs(curv) - 0.6) / 0.6
    v = max(v, 0.1)
    w = v * curv
    if collide(grid, info, x, y, th):
        return False
    step = 0.05 / v
    px, py, pt, i = x, y, th, 1
    while i * step < horizon:
        i += 1
        px, py, pt = px + step * v * math.cos(pt), py + step * v * math.sin(pt), pt + step * w
        if math.hypot(px - x, py - y) > dist:
            break
        if collide(grid, info, px, py, pt):
            return False
    return True


def judge(grid, info, pose, path_local, lookahead, rotate_min, horizon):
    """('band'|'arc'|'rotate_then_arc'|'rotate_then_blocked'|'arc_blocked')"""
    if collide(grid, info, *pose):
        return 'band'
    carrot = carrot_of(path_local, lookahead)
    heading = math.atan2(carrot[1], carrot[0])
    if abs(heading) > rotate_min:
        # 제자리에서 carrot을 향해 돈다. RPP는 |각| <= rotate_min이 되면 원호로 바꾼다(그 시점의 방향으로 판정).
        turn = heading - math.copysign(rotate_min, heading)
        new = (pose[0], pose[1], pose[2] + turn)
        c, s = math.cos(-turn), math.sin(-turn)
        car = (c * carrot[0] - s * carrot[1], s * carrot[0] + c * carrot[1])
        return 'rotate_then_arc' if arc_ok(grid, info, new, car, horizon) else 'rotate_then_blocked'
    return 'arc' if arc_ok(grid, info, pose, carrot, horizon) else 'arc_blocked'


def samples(dirs):
    for run in map(Path, dirs):
        for f in sorted(glob.glob(str(run / 'grids_stall_*.npz'))):
            z = np.load(f)
            if 'plan' not in z or len(z['plan']) < 3 or float(z['wall']) - float(z['plan_meta'][1]) > 3.0:
                continue
            px, py, pa = z['pose']
            tx, ty, yaw = z['map_odom']
            c, s = math.cos(yaw), math.sin(yaw)
            odom = (c * (px - tx) + s * (py - ty), -s * (px - tx) + c * (py - ty), pa - yaw)
            rel = z['plan'] - (px, py)
            cp, sp = math.cos(pa), math.sin(pa)
            local_path = np.stack([cp * rel[:, 0] + sp * rel[:, 1], -sp * rel[:, 0] + cp * rel[:, 1]], axis=1)
            yield run.name, Path(f).stem[-3:], z['local'], z['local_info'], odom, local_path


if __name__ == '__main__':
    data = list(samples(sys.argv[1:]))
    print('fresh stall samples', len(data), 'runs', len({d[0] for d in data}))
    print('config(lookahead, rotate_min, horizon): counts  | progress = arc + rotate_then_arc')
    for cfg in ((0.4, 0.785, 2.0), (0.4, 0.35, 2.0), (0.4, 0.17, 2.0), (0.3, 0.785, 2.0), (0.3, 0.35, 2.0), (0.25, 0.35, 2.0), (0.25, 0.17, 2.0),
                (0.4, 0.785, 1.0), (0.3, 0.35, 1.0)):
        counts = {}
        per_run = {}
        for name, k, grid, info, pose, path in data:
            r = judge(grid, info, pose, path, *cfg)
            counts[r] = counts.get(r, 0) + 1
            if r in ('arc', 'rotate_then_arc'):
                per_run[name] = per_run.get(name, 0) + 1
        print(cfg, counts, '| progress', counts.get('arc', 0) + counts.get('rotate_then_arc', 0), 'runs_with_progress', len(per_run))
