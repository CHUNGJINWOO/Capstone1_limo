#!/usr/bin/env python3
"""[Claude-06] automap_v65의 옛 형식(단일 상자) 3 run 재계산. recompute.py의 함수만 재사용(읽기만)."""
import ast, json, math
from pathlib import Path
src = (Path(__file__).parent / 'recompute.py').read_text()
head = src.split("claimed = {}")[0]
exec(head)
for run in sorted((D7 / 'automap_v65/runs').glob('am[134]_*')):
    o = json.loads((run / 'obstacle.json').read_text()); x, y = o['box_map_xy']
    w = [float(v) for v in (run / 'ctl/box.request').read_text().split()]
    gt, bad = read_gt(run / 'gt.csv'); P = gt[gt[:, 0] >= o['spawned_t']]
    d = exact(P[:, 1:4], x, y)
    du = np.maximum(abs(P[:, 1] - x) - B, 0); dv = np.maximum(abs(P[:, 2] - y) - B, 0)
    m4 = ns['footprint_separation'](P.tolist(), x, y)
    res = json.loads((run / 'result_automap.json').read_text())
    chk = [(c.get('name'), c['status']) for c in res['checks'] if 'clear' in c.get('name', '') or 'touch' in c.get('name', '')]
    print(run.name, 'M1 %.4f M3 %.4f M4 %.4f' % (d.min(), np.hypot(du, dv).min(), m4), 'bad', bad, '위치 대조 %.4f' % math.hypot(w[0] - 10.09 - x, w[1] + 6.98 - y), '크기', w[2], chk)
