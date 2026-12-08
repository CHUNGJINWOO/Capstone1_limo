#!/usr/bin/env python3
"""두 EKF 재생 결과를 같은 stamp로 맞춰 비교한다(정상 주행 회귀). 사용: compare.py <base.json> <후보.json>"""
import bisect
import json
import math
import sys

a, b = (json.load(open(p))['rows'] for p in sys.argv[1:3])
bt = [r[0] for r in b]
d, dy, dv = [], [], []
path = 0.0
for i, r in enumerate(a):
    j = bisect.bisect_left(bt, r[0])
    if j >= len(b) or abs(bt[j] - r[0]) > 0.05:
        continue
    s = b[j]
    d.append(math.hypot(r[1] - s[1], r[2] - s[2]))
    dy.append(abs(math.atan2(math.sin(r[3] - s[3]), math.cos(r[3] - s[3]))))
    dv.append(abs(r[4] - s[4]))
for p, q in zip(a, a[1:]):
    path += math.hypot(q[1] - p[1], q[2] - p[2])
gaps = [q[0] - p[0] for p, q in zip(a, a[1:]) if q[0] - p[0] > 0.5]
print(f'matched {len(d)}/{len(a)}  duration {a[-1][0]-a[0][0]:.0f}s  base path {path:.2f} m  output gaps>0.5s {len(gaps)}')
for name, v in (('pos diff m', d), ('yaw diff rad', dy), ('vx diff m/s', dv)):
    s = sorted(v)
    print(f'{name}: median {s[len(s)//2]:.4f}  p95 {s[int(len(s)*.95)]:.4f}  max {s[-1]:.4f}  final {v[-1]:.4f}')
print('max |vx| base %.3f  cand %.3f' % (max(abs(r[4]) for r in a), max(abs(r[4]) for r in b)))
