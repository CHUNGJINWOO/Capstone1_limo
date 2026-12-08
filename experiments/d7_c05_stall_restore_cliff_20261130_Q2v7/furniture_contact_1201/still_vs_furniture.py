#!/usr/bin/env python3
"""[Claude-05 12-01] 가구·벽 접촉과 정지·교착의 관계(읽기만, sim). 정지 구간 = stills.py와 같은 정의(맵핑 RUNNING~PAUSE 요청,
5 cm·1 rad 안 15 s 이상). 접촉 = 모의 외형이 충돌 형상(높이 0.005~0.125 m)에서 0.005 m 이하. 한 정지 구간의 표본 절반 이상이
접촉이면 '접촉 상태의 정지'로 센다. 대조: 명령(locked.csv)이 있는 0.5 s 창에서 명령의 40 % 미만만 움직인 비율.
[한계] 겹침 거리는 투영 계산이라 1~3 cm의 오차가 있다(경사면). 접촉이 정지의 **원인**임을 증명하지 않는다.
사용(Q2v7 폴더에서): nice -n 10 python3 -s -B furniture_contact_1201/still_vs_furniture.py"""
import collections
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'harness_fix3_1201/tests/gazebo'))
import contact_judge as J  # noqa: E402
import world_geom as W  # noqa: E402
from geom2d import OUTLINES, distances  # noqa: E402

repo = next(p for p in HERE.parents if (p / 'capstone_ws').is_dir())
world = W.load_world(repo / 'experiments/office_limo_sim_20261113/office_limo.world', repo)
cache, total, windows, per_set, rows_out = {}, collections.Counter(), {'far': [0, 0], 'touch': [0, 0]}, {}, []


def spans(seg):
    out, j = [], 0
    for i in range(1, len(seg)):
        if math.hypot(seg[i][1] - seg[j][1], seg[i][2] - seg[j][2]) > 0.05 or \
                abs(math.atan2(math.sin(seg[i][3] - seg[j][3]), math.cos(seg[i][3] - seg[j][3]))) > 1.0:
            if seg[i - 1][0] - seg[j][0] >= 15:
                out.append((j, i))
            j = i
    if len(seg) and seg[-1][0] - seg[j][0] >= 15:
        out.append((j, len(seg)))
    return out


for run in sorted(p for p in Path('.').glob('*/runs/*') if p.is_dir()):
    gt, _ = J.read_gt(run / 'gt.csv')
    origin = W.run_origin(run)
    try:
        events = [json.loads(l) for l in (run / 'automap_gate_log.jsonl').read_text().splitlines()]
        locked = np.loadtxt(run / 'locked.csv', delimiter=',', ndmin=2)
    except (OSError, ValueError):
        total['runs_no_data'] += 1
        continue
    states = {}
    for e in events:
        if e.get('type') == 'mapping':
            states.setdefault(e['state'], e['gate_t_wall'])
    if gt is None or origin is None or 'RUNNING' not in states:
        total['runs_no_data'] += 1
        continue
    a = np.array([r[:4] for r in gt])
    a = a[(a[:, 0] >= states['RUNNING']) & (a[:, 0] <= states.get('PAUSE_REQUESTED', a[-1, 0]))]
    if len(a) < 100:
        total['runs_no_data'] += 1
        continue
    if origin not in cache:
        segs = W.band_segments(world, origin, 0.005, 0.125)[0]
        cache[origin] = (segs, W.Index(segs, 0.45))
    segs, index = cache[origin]
    step = a[::5]
    touch = np.zeros(len(step), bool)
    far = np.zeros(len(step), bool)
    for i, (_, x, y, yaw) in enumerate(step):
        ids = index.near(x, y)
        d = 9.0 if ids is None else float(distances(segs[ids], x, y, yaw, OUTLINES['sim']).min())
        touch[i], far[i] = d <= J.CONTACT_M, d > 0.05
    for i in range(0, len(step), 5):
        t = step[i, 0]
        j = int(np.searchsorted(step[:, 0], t + 0.5))
        c = locked[(locked[:, 0] >= t) & (locked[:, 0] < t + 0.5)]
        key = 'touch' if touch[i] else 'far' if far[i] else None
        if j >= len(step) or len(c) < 10 or key is None:
            continue
        cmd, turn = np.abs(c[:, 1]).mean() * 0.5, np.abs(c[:, 2]).mean() * 0.5
        if not (cmd > 0.02 or turn > 0.05):
            continue
        moved = math.hypot(step[j, 1] - step[i, 1], step[j, 2] - step[i, 2])
        rot = abs(math.atan2(math.sin(step[j, 3] - step[i, 3]), math.cos(step[j, 3] - step[i, 3])))
        windows[key][0] += 1
        windows[key][1] += bool((moved < 0.4 * cmd if cmd > 0.02 else True) and (rot < 0.4 * turn if turn > 0.05 else True))
    found = spans(step)
    still = sum(step[j - 1, 0] - step[i, 0] for i, j in found)
    stuck = sum(step[j - 1, 0] - step[i, 0] for i, j in found if touch[i:j].mean() >= 0.5)
    drive = step[-1, 0] - step[0, 0]
    s = per_set.setdefault(run.parent.parent.name, collections.Counter())
    for c in (total, s):
        c['runs'] += 1
        c['drive_s'] += drive
        c['still_s'] += still
        c['still_touching_s'] += stuck
        c['runs_touched'] += bool(touch.any())
        c['still_spans'] += len(found)
        c['still_spans_touching'] += sum(1 for i, j in found if touch[i:j].mean() >= 0.5)
    rows_out.append({'run': str(run), 'drive_s': round(float(drive)), 'still_s': round(float(still)),
                     'still_touching_s': round(float(stuck)), 'touch_s': round(float(touch.sum() * 0.1), 1)})

print('| 묶음 | run | 가구·벽에 닿은 run | 맵핑 s | 정지 s | 그중 접촉 상태 s | 정지 구간 | 그중 접촉 |')
print('|---|---|---|---|---|---|---|---|')
for name, c in sorted(per_set.items()) + [('**합계**', total)]:
    print('| %s | %d | %d | %.0f | %.0f | %.0f | %d | %d |' % (name, c['runs'], c['runs_touched'], c['drive_s'], c['still_s'],
          c['still_touching_s'], c['still_spans'], c['still_spans_touching']))
print()
print('자료 부족으로 제외한 run: %d' % total['runs_no_data'])
for k, (n, b) in windows.items():
    print('명령이 있는 0.5 s 창(%s): %d개 중 움직이지 않음 %d = %.1f %%' % ('접촉' if k == 'touch' else '5 cm 밖', n, b, 100 * b / max(n, 1)))
(HERE / 'still_vs_furniture.json').write_text(json.dumps(rows_out, indent=1))
