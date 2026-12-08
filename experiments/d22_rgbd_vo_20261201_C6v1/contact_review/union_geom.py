#!/usr/bin/env python3
"""[Claude-06] 외곽 사각형 대신 model.sdf 충돌 형상의 윗면 합(몸체 0.28x0.13 + 바퀴 4개 0.09x0.045)과 상자의 간격. 읽기만."""
import json, math
from pathlib import Path
import numpy as np
src = (Path(__file__).parent / 'recompute.py').read_text()
exec(src.split("claimed = {}")[0])
PARTS = [(0, 0, 0.14, 0.065)] + [(sx * 0.10, sy * 0.0925, 0.045, 0.0225) for sx in (1, -1) for sy in (1, -1)]
rows = json.load(open('rows.json'))
res = {}
for r in rows:
    if r['m1'] is None or r['m1'] > 0.03: continue
    top, name = r['run'].split('/'); run = D7 / top / 'runs' / name
    b = next(b for b in json.loads((run / 'obstacle.json').read_text())['boxes'] if b['n'] == r['n'])
    gt, _ = read_gt(run / 'gt.csv'); P = gt[gt[:, 0] >= b['t']]
    X = P[:, 1:4]; X = X[np.hypot(X[:, 0] - b['xy'][0], X[:, 1] - b['xy'][1]) < 0.6]
    d = []
    for cx, cy, hl, hw in PARTS:
        c, s = np.cos(X[:, 2]), np.sin(X[:, 2])
        Q = np.stack([X[:, 0] + c * cx - s * cy, X[:, 1] + s * cx + c * cy, X[:, 2]], 1)
        R = corners(Q, hl, hw)
        # exact()와 같은 계산을 부품 크기로
        g = dict(HL=hl, HW=hw); old = (HL, HW); HL, HW = hl, hw
        d.append(exact(Q, *b['xy'])); HL, HW = old
    d = np.array(d); m = float(d.min())
    print('%s #%d 높이 %.2f 외곽 %.4f 형상합 %.4f 가장 가까운 부품 %s' % (r['run'], r['n'], b.get('height_m', float('nan')), r['m1'], m, ['몸체', '앞좌', '앞우', '뒤좌', '뒤우'][int(d.min(1).argmin())]))
