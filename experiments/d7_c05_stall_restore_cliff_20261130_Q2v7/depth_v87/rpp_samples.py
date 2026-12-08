#!/usr/bin/env python3
"""[Claude-05] 표본별: 흉내 판정(현재 값), carrot 방향, 그 뒤 8 s 동안 참값 회전·이동, 제어기 로그의 collision 수(읽기만)."""
import glob, math, re, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
import rpp_emulate as E
for run in map(Path, sys.argv[1:]):
    gt = None
    log = None
    for f in sorted(glob.glob(str(run / 'grids_stall_*.npz'))):
        z = np.load(f)
        s = [x for x in E.samples([run]) if x[1] == Path(f).stem[-3:]]
        if not s:
            continue
        _, k, grid, info, pose, path = s[0]
        if gt is None:
            gt = np.array([[float(v) for v in l.split(',')] for l in (run / 'gt.csv').read_text().split()])[:, :4]
            log = [float(m.group(1)) for m in re.finditer(r'\[(\d{10}\.\d+)\][^\n]*detected collision ahead', next(run.glob('central*automap.log')).read_text(errors='replace'))]
        w = float(z['wall'])
        a = gt[np.searchsorted(gt[:, 0], w)]
        b = gt[min(np.searchsorted(gt[:, 0], w + 8), len(gt) - 1)]
        car = E.carrot_of(path, 0.4)
        print(run.name[:16], k, E.judge(grid, info, pose, path, 0.4, 0.785, 2.0).ljust(18), 'heading_deg %4d' % math.degrees(math.atan2(car[1], car[0])),
              '| next8s turn %.2f rad move %.3f m | collision msgs %d' % (abs(math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))), math.hypot(b[1] - a[1], b[2] - a[2]),
              sum(w - 1 <= t <= w + 8 for t in log)))
