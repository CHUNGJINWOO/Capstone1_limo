#!/usr/bin/env python3
"""[Claude-05] 지난 run의 접촉 판정 재계산(읽기만, 기존 판정은 바꾸지 않는다). run마다 도구의 PASS/FAIL(driver_automap.log)과
참값 재계산(상자를 놓은 뒤 실행 끝까지, 로봇 중심 0.8 m 안 표본)의 최소 외곽 간격을 나란히 낸다.
사용: python3 -B harness_fix_1201/recheck_contacts.py > 표.md   (작업 폴더에서)"""
import json
import math
import re
from pathlib import Path


def separation(x, y, a, bx, by):
    c, s = math.cos(a), math.sin(a)
    best = 9.0
    for i in range(81):
        for u, v in (((i / 40 - 1) * 0.145, 0.115), ((i / 40 - 1) * 0.145, -0.115), (0.145, (i / 40 - 1) * 0.115), (-0.145, (i / 40 - 1) * 0.115)):
            px, py = x + c * u - s * v, y + s * u + c * v
            best = min(best, math.hypot(max(abs(px - bx) - 0.15, 0), max(abs(py - by) - 0.15, 0)))
    return best


print('| run | 상자 | 재계산 전체 최소 [m] | 관찰 창 최소 [m] | 도구 판정(전체) | 도구 판정(창) | 비고 |')
print('|---|---|---|---|---|---|---|')
tot = hit = 0
for f in sorted(Path('.').glob('*/runs/*/obstacle.json')):
    run = f.parent
    try:
        boxes = json.load(open(f))['boxes']
        gt = [[float(v) for v in l.split(',')] for l in (run / 'gt.csv').read_text().split()]
    except (OSError, ValueError, KeyError):
        print('| %s | ? | 자료 없음 | | | | 자료 없음 |' % run)
        continue
    log = ''.join(p.read_text(errors='replace') for p in run.glob('driver*automap.log'))
    whole = re.findall(r'^\[(PASS|FAIL)\] boxes_footprint_clear_whole_run', log, re.M)
    watch = re.findall(r'^\[(PASS|FAIL)\] obstacle_footprint_clear', log, re.M)
    for i, b in enumerate(boxes):
        x, y = b['xy']
        vals = [separation(r[1], r[2], r[3], x, y) for r in gt if r[0] >= b['t'] and math.hypot(r[1] - x, r[2] - y) < 0.8]
        m = min(vals) if vals else None
        w = b.get('min_footprint_separation_m')
        approached = vals != []
        tot += approached
        contact = m is not None and m <= 0.005
        hit += contact
        wv = watch[i] if i < len(watch) else '-'
        hv = whole[0] if whole else '-'
        note = []
        if contact:
            note.append('접촉')
            if hv == 'PASS' or wv == 'PASS':
                note.append('도구는 PASS')
        elif m is not None and m <= 0.01:
            note.append('0.01 이하')
        if m is None:
            note.append('접근 안 함')
        print('| %s/%s | %d | %s | %s | %s | %s | %s |' % (run.parts[0], run.name, b['n'], '-' if m is None else '%.4f' % m,
              '-' if w is None else '%.3f' % w, hv, wv, ', '.join(note)))
print()
print('접근한 상자 %d건 중 재계산 접촉(≤0.005 m) %d건.' % (tot, hit))
