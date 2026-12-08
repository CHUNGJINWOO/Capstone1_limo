#!/usr/bin/env python3
"""[Claude-05] 상자 시험의 시간 흐름(읽기만): 참값 간격·costmap 점유 칸·명령 속도. 사용: python3 box_trace.py runs/<id> <상자번호>"""
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
run, n = Path(sys.argv[1]), int(sys.argv[2])
box = next(b for b in json.load(open(run / 'obstacle.json'))['boxes'] if b['n'] == n)
bx, by = box['xy']
rows = lambda name: [[float(v) for v in l.split(',')] for l in open(run / (name + '.csv')).read().split()]
gt = [r for r in rows('gt') if r[0] >= box['t']]
cmd = rows('locked')


def sep(x, y, a):
    c, s = math.cos(a), math.sin(a)
    best = 9.0
    for i in range(41):
        for j in (0, 40):
            for u, v in (((i / 20 - 1) * 0.145, (j / 20 - 1) * 0.115), ((j / 20 - 1) * 0.145, (i / 20 - 1) * 0.115)):
                px, py = x + c * u - s * v, y + s * u + c * v
                best = min(best, math.hypot(max(abs(px - bx) - 0.15, 0), max(abs(py - by) - 0.15, 0)))
    return best


first = None
print('t range bearing view local global | min_sep cmd(v,w) 참값간격은 참값 좌표, costmap은 SLAM 좌표')
for w in box['watch']:
    t = box['t'] + w['t']
    seg = [r for r in gt if t - 1.2 < r[0] <= t]
    m = min((sep(r[1], r[2], r[3]) for r in seg), default=None)
    c = [r for r in cmd if t - 1.2 < r[0] <= t]
    v = max((r[1] for r in c), default=0), max((abs(r[2]) for r in c), default=0)
    p = seg[-1] if seg else None
    print(w['t'], w['range'], w['bearing'], int(w['in_view']), w['local'], w['global'], '|', None if m is None else round(m, 3),
          (round(v[0], 2), round(v[1], 2)), None if p is None else (round(p[1], 2), round(p[2], 2), round(p[3], 2)))
for r in gt:
    if sep(r[1], r[2], r[3]) <= 0.005:
        print('first_contact_t', round(r[0] - box['t'], 1), 'gt', round(r[1], 2), round(r[2], 2), round(r[3], 2), 'box', round(bx, 2), round(by, 2))
        break
