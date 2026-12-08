#!/usr/bin/env python3
"""[Claude-05] LiDAR odom과 참값의 비교(읽기만, sim): 5 s 구간의 상대 이동 어긋남과 정지 구간 흔들림. 사용: python3 odom_error.py runs/<id> [...]
이동 구간: 참값이 5 s에 0.1 m 이상 움직이거나 0.3 rad 이상 돈 구간. 정지 구간: 참값 이동 1 cm·회전 0.02 rad 미만."""
import math
import sys
from pathlib import Path

import numpy as np

WIN = 5.0


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


for run in map(Path, sys.argv[1:]):
    try:
        gt = np.array([[float(v) for v in l.split(',')] for l in (run / 'gt.csv').read_text().split()])[:, :4]
        od = np.array([[float(v) for v in l.split(',')] for l in (run / 'odom_lidar.csv').read_text().split()])
    except (OSError, ValueError, IndexError):
        print(run.name, 'NO_ODOM_LOG')
        continue
    move, still, yaw_err = [], [], []
    t = od[0, 0]
    while t + WIN <= od[-1, 0]:
        pick = lambda a, when: a[min(np.searchsorted(a[:, 0], when), len(a) - 1)]
        rel = []
        for a in (gt, od):
            p, q = pick(a, t), pick(a, t + WIN)
            dx, dy = q[1] - p[1], q[2] - p[2]
            c, s = math.cos(p[3]), math.sin(p[3])
            rel.append((c * dx + s * dy, -s * dx + c * dy, wrap(q[3] - p[3])))
        g, o = rel
        e = math.hypot(o[0] - g[0], o[1] - g[1])
        seg = gt[(gt[:, 0] >= t) & (gt[:, 0] <= t + WIN)]
        path = float(np.hypot(np.diff(seg[:, 1]), np.diff(seg[:, 2])).sum()) if len(seg) > 1 else 0.0
        if math.hypot(g[0], g[1]) >= 0.1 or abs(g[2]) >= 0.3:
            move.append(e)
            yaw_err.append(abs(wrap(o[2] - g[2])))
        elif path < 0.01 and abs(g[2]) < 0.02:
            still.append(math.hypot(o[0], o[1]))
        t += 1.0
    q = lambda v, p: None if not v else round(float(np.percentile(v, p)), 3)
    print(run.name[:40].ljust(40), 'move_n', len(move), 'err_m p50', q(move, 50), 'p90', q(move, 90), 'max', q(move, 100),
          'yaw_p90_rad', q(yaw_err, 90), '| still_n', len(still), 'jitter_m p90', q(still, 90), 'max', q(still, 100))
