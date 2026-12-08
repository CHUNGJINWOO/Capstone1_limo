#!/usr/bin/env python3
"""[Claude-05] 상자를 놓은 뒤 실행 끝까지(관찰 창 밖 포함) 참값 로봇 외곽(0.29×0.23 m)과 상자(한 변 0.30 m) 사이 최소 간격(읽기만, sim).
사용: python3 whole_sep.py <runs 상위 폴더> <run 이름 ...>"""
import json
import math
import sys
from pathlib import Path


def separation(x, y, a, bx, by):
    c, s = math.cos(a), math.sin(a)
    best = 9.0
    for i in range(81):
        for u, v in (((i / 40 - 1) * 0.145, 0.115), ((i / 40 - 1) * 0.145, -0.115), (0.145, (i / 40 - 1) * 0.115), (-0.145, (i / 40 - 1) * 0.115)):
            px, py = x + c * u - s * v, y + s * u + c * v
            best = min(best, math.hypot(max(abs(px - bx) - 0.15, 0), max(abs(py - by) - 0.15, 0)))
    return best


root = Path(sys.argv[1])
for name in sys.argv[2:]:
    run = root / name
    if not (run / 'obstacle.json').is_file():
        continue
    gt = [[float(v) for v in l.split(',')] for l in (run / 'gt.csv').read_text().split()]
    for b in json.load(open(run / 'obstacle.json'))['boxes']:
        x, y = b['xy']
        watch_end = b['t'] + (b['watch'][-1]['t'] if b['watch'] else 0)
        vals = [(separation(r[1], r[2], r[3], x, y), r[0] - b['t']) for r in gt if r[0] >= b['t'] and math.hypot(r[1] - x, r[2] - y) < 0.8]
        if not vals:
            continue
        m = min(vals)
        print('%-36s box %d whole_min %.4f m at %6.1f s (watch ends %5.1f s) | in_watch_min %s' % (
            name, b['n'], m[0], m[1], watch_end - b['t'], round(b['min_footprint_separation_m'], 3)))
