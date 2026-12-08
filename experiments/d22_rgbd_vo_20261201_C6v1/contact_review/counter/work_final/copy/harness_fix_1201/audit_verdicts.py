#!/usr/bin/env python3
"""[Claude-05] 결함이 있던 상자 접촉 점검(automap_driver.py)이 낸 모든 판정의 재검토(읽기만, 기존 기록은 바꾸지 않는다).
대상: 상자 계획(obstacle|lowboxes)으로 돌렸거나 점검 줄이 있는 모든 run. 원 판정은 driver*automap.log, 재계산은 gt.csv와 obstacle.json.
새 규칙(contact_judge): 값이 있고 0.01 m 초과일 때만 PASS. 창 = 상자를 놓은 때부터 마지막 관찰 표본까지, 전체 = 놓은 때부터 기록 끝까지.
사용(작업 폴더에서): python3 -B harness_fix_1201/audit_verdicts.py"""
import json
import math
import re
from pathlib import Path


def separation(x, y, a, bx, by, half=0.15):
    c, s = math.cos(a), math.sin(a)
    best = 9.0
    for i in range(81):
        for u, v in (((i / 40 - 1) * 0.145, 0.115), ((i / 40 - 1) * 0.145, -0.115), (0.145, (i / 40 - 1) * 0.115), (-0.145, (i / 40 - 1) * 0.115)):
            px, py = x + c * u - s * v, y + s * u + c * v
            best = min(best, math.hypot(max(abs(px - bx) - half, 0), max(abs(py - by) - half, 0)))
    return best


def judge(v):
    return 'PASS' if v is not None and v > 0.01 else 'FAIL'


rows, nodata, runs = [], [], 0
for run in sorted(Path('.').glob('*/runs/*')):
    logs = sorted(run.glob('driver*.log'))
    log = ''.join(p.read_text(errors='replace') for p in logs)
    pre = Path(run.parts[0]) / 'console' / run.name / 'pre.txt'
    plan = re.search(r'plan=(\w+)', pre.read_text(errors='replace')).group(1) if pre.is_file() else None
    o_checks = re.findall(r'^\[(PASS|FAIL)\] obstacle_footprint_clear (.*)$', log, re.M)
    w_checks = re.findall(r'^\[(PASS|FAIL)\] boxes_footprint_clear_whole_run (.*)$', log, re.M)
    if plan not in ('obstacle', 'lowboxes') and not o_checks and not w_checks and not (run / 'obstacle.json').is_file():
        continue
    runs += 1
    boxes, gt = [], []
    try:
        data = json.load(open(run / 'obstacle.json'))
        boxes = data['boxes'] if 'boxes' in data else [{'n': 1, 'xy': data['box_map_xy'], 't': data['spawned_t'], 'watch': None}]
        gt = [[float(v) for v in l.split(',')] for l in (run / 'gt.csv').read_text().split()]
    except (OSError, ValueError, KeyError):
        pass
    if not boxes:
        nodata.append((str(run), plan, '상자 기록 없음(obstacle.json 없음)', len(o_checks), len(w_checks), log.count('obstacle_injected_ahead NOT_RUN')))
        continue
    for i, b in enumerate(boxes):
        x, y = b['xy']
        end = b['t'] + b['watch'][-1]['t'] if b.get('watch') else None
        after = [r for r in gt if r[0] >= b['t']]
        win = [r for r in after if end is None or r[0] <= end]
        w = min((separation(r[1], r[2], r[3], x, y) for r in win), default=None) if end is not None else None
        a = min((separation(r[1], r[2], r[3], x, y) for r in after), default=None)
        o = o_checks[i] if i < len(o_checks) else None
        wv = w_checks[0] if w_checks else None
        rows.append((str(run), b['n'], None if o is None else o[0], w, None if wv is None else wv[0], a, o))

fmt = lambda v: '-' if v is None else '%.4f' % v
print('## 판정 표')
print('| run | 상자 | 창 점검: 원 | 창 재계산 최소 [m] | 창 새 판정 | 전체 점검: 원 | 전체 재계산 최소 [m] | 전체 새 판정 | 달라짐 |')
print('|---|---|---|---|---|---|---|---|---|')
flip_w = flip_a = none_w = contact = 0
for run, n, ov, w, wv, a, o in rows:
    nw = '-' if w is None else judge(w)
    na = judge(a)
    diff = []
    if ov is not None and w is not None and ov != nw:
        diff.append('창 %s→%s' % (ov, nw)); flip_w += 1
    if ov == 'PASS' and o is not None and 'None' in o[1]:
        diff.append('창 PASS(자료 없음)→FAIL'); none_w += 1
    if wv is not None and wv != na:
        diff.append('전체(이 상자) %s→%s' % (wv, na)); flip_a += wv == 'PASS'
    contact += a is not None and a <= 0.005
    print('| %s | %d | %s | %s | %s | %s | %s | %s | %s |' % (run, n, ov or '점검 없음', fmt(w), nw, wv or '점검 없음', fmt(a), na, ', '.join(diff)))
print()
print('## 상자 자료가 없는 run')
print('| run | 계획 | 사유 | 창 점검 줄 | 전체 점검 줄 | 배치 NOT_RUN |')
print('|---|---|---|---|---|---|')
for r in nodata:
    print('| %s | %s | %s | %d | %d | %d |' % r)
print()
print('## 합계')
print('- 대상 run %d, 상자 기록이 있는 상자 %d건, 상자 자료가 없는 run %d' % (runs, len(rows), len(nodata)))
print('- 창 점검 원 판정과 새 판정이 다른 상자 %d건, 그중 자료 없음 PASS %d건' % (flip_w, none_w))
print('- 전체 점검 원 PASS인데 새 판정이 FAIL인 상자 %d건' % flip_a)
print('- 전체 재계산 접촉(≤0.005 m) %d건' % contact)
