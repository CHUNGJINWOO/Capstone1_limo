#!/usr/bin/env python3
"""[Claude-05] 제자리 회전 구간(명령 v=0, |w|>0.1이 3 s 이상 이어짐)에서 참값 중심 이동과 LiDAR odom 이동의 비교(읽기만, sim).
사용: python3 -B rotation_miss.py <run 폴더 ...>. 회전각 1 rad 이상 구간만 센다."""
import math
import sys
from pathlib import Path

import numpy as np

total = []
for run in map(Path, sys.argv[1:]):
    try:
        load = lambda n: np.array([[float(v) for v in l.split(',')] for l in (run / (n + '.csv')).read_text().split()])
        gt, cmd, od = load('gt')[:, :4], load('locked'), load('odom_lidar')
    except (OSError, ValueError, IndexError):
        print(run.name, 'NO_ODOM_LOG')
        continue
    rows, i, n = [], 0, len(cmd)
    while i < n:
        if abs(cmd[i, 1]) < 0.005 and abs(cmd[i, 2]) > 0.1:
            j = i
            while j + 1 < n and abs(cmd[j + 1, 1]) < 0.005 and abs(cmd[j + 1, 2]) > 0.1 and cmd[j + 1, 0] - cmd[j, 0] < 0.3:
                j += 1
            a, b = cmd[i, 0], cmd[j, 0]
            if b - a >= 3:
                pick = lambda m, t: m[min(np.searchsorted(m[:, 0], t), len(m) - 1)]
                g0, g1, o0, o1 = pick(gt, a), pick(gt, b), pick(od, a), pick(od, b)
                rot = g0[3] - o0[3]
                gd = (g1[1] - g0[1], g1[2] - g0[2])
                dx, dy = o1[1] - o0[1], o1[2] - o0[2]
                od_w = (math.cos(rot) * dx - math.sin(rot) * dy, math.sin(rot) * dx + math.cos(rot) * dy)
                angle = abs(math.atan2(math.sin(g1[3] - g0[3]), math.cos(g1[3] - g0[3])))
                if angle >= 1.0:
                    rows.append((angle, math.hypot(*gd), math.hypot(dx, dy), math.hypot(od_w[0] - gd[0], od_w[1] - gd[1])))
            i = j + 1
        else:
            i += 1
    total += rows
    if rows:
        r = np.array(rows)
        print('%-36s n %2d | truth_move p50 %.3f max %.3f | odom_move p50 %.3f | miss p50 %.3f p90 %.3f max %.3f m' % (
            run.name[:36], len(r), np.median(r[:, 1]), r[:, 1].max(), np.median(r[:, 2]), np.median(r[:, 3]), np.percentile(r[:, 3], 90), r[:, 3].max()))
if total:
    r = np.array(total)
    print('ALL n %d | truth_move p50 %.3f p90 %.3f | miss p50 %.3f p90 %.3f max %.3f m | miss>0.08m: %d' % (
        len(r), np.median(r[:, 1]), np.percentile(r[:, 1], 90), np.median(r[:, 3]), np.percentile(r[:, 3], 90), r[:, 3].max(), int((r[:, 3] > 0.08).sum())))
