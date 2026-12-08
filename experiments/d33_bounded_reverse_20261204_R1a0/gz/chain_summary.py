#!/usr/bin/env python3
"""chain.csv 와 world.csv 를 1 s 칸으로 요약: 단계별 명령(평균 vx/wz)과 참값 자세. 사용: chain_summary.py <실행 폴더> <상자 후 시작 epoch> <초>"""
import sys
from pathlib import Path
d = Path(sys.argv[1]); t0 = float(sys.argv[2]); n = int(sys.argv[3])
names = ['cmd_vel_nav', 'cmd_vel_smoothed', 'cmd_vel_cm', 'cmd_vel_checked', 'cmd_vel_locked']
cell = {}
for line in (d / 'chain.csv').read_text().split('\n')[:-1]:
    t, k, v, w = line.split(',')
    cell.setdefault((int((float(t) - t0) // 1), k), []).append((float(v), float(w)))
pose = {}
for line in (d / 'world.csv').read_text().split('\n')[:-1]:
    r = line.split(',')
    if r[1] == 'POSE':
        pose[int((float(r[0]) - t0) // 1)] = tuple(round(float(x), 2) for x in r[2:5])
print('s  ' + ' | '.join(x[8:] for x in names) + ' | pose')
for s in range(-1, n):
    out = []
    for k in names:
        c = cell.get((s, k))
        out.append('%+.2f/%+.2f(%d)' % (sum(a for a, _ in c) / len(c), sum(b for _, b in c) / len(c), len(c)) if c else '-')
    print(s, ' | '.join(out), '|', pose.get(s))
