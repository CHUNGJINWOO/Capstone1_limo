#!/usr/bin/env python3
"""[Claude-04] 읽기 전용(시뮬): 마지막 SLAM 보정 이후의 이동·회전과 odom 회전 오차로 저장 직전 방향 오차가 설명되는지 본다.
'마지막 보정' = 로봇이 서 있는 표본끼리 비교해 map←odom이 1° 또는 5 cm 넘게 바뀐 마지막 시점(회전 중 시각차 잡음 제외).
사용: python3 -B yaw_decomp.py <reval_v85 폴더>"""
import bisect, json, math, sys
from pathlib import Path

ROOT = Path(sys.argv[1])
wrap = lambda a: math.atan2(math.sin(a), math.cos(a))
deg = math.degrees
print('run             | still groups: t(s)  gt_xy         yerr(deg) corr_yaw | since previous group: gt_move(m) odom_move(m) gt_turn odom_turn  d_corr(deg)')
for run in sorted((ROOT / 'runs').iterdir()):
    if not (run / 'odom_lidar.csv').is_file() or not (run / 'cli_save' / 'before.json').is_file():
        continue
    if len(sys.argv) > 2 and run.name[:4] not in sys.argv[2:]:
        continue
    load = lambda n: [[float(v) for v in x.split(',')][:4] for x in (run / n).read_text().split()]
    gt, od = load('gt.csv'), load('odom_lidar.csv')
    gk, ok = [r[0] for r in gt], [r[0] for r in od]
    near = lambda a, k, t: a[min(bisect.bisect_left(k, t), len(a) - 1)]
    states = {}
    for x in (run / 'automap_gate_log.jsonl').read_text().splitlines():
        e = json.loads(x)
        if e.get('type') == 'mapping':
            states.setdefault(e['state'], e['gate_t_wall'])
    t0 = states['RUNNING']
    rows = []
    for x in (run / 'driver_topics.jsonl').read_text().splitlines():
        d = json.loads(x)
        if d['topic'] == 'gate' and d['t'] >= t0:
            p = (d['data'].get('localization') or {}).get('pose')
            if p:
                rows.append((d['t'], p, near(od, ok, d['t'])[1:], near(gt, gk, d['t'])[1:]))
    # 정지 묶음: 참값이 1.5 s 이상 거의 서 있는 구간의 마지막 표본
    groups, start = [], 0
    for i in range(1, len(rows) + 1):
        if i == len(rows) or math.hypot(rows[i][3][0] - rows[start][3][0], rows[i][3][1] - rows[start][3][1]) > 0.01 or abs(wrap(rows[i][3][2] - rows[start][3][2])) > 0.02:
            if rows[i - 1][0] - rows[start][0] >= 1.5:
                groups.append(rows[i - 1])
            start = i
    print(run.name)
    prev = None
    out = []
    for t, p, o, g in groups:
        c = wrap(p[2] - o[2])
        line = (t - t0, g, deg(wrap(p[2] - g[2])), deg(c))
        if prev:
            pt, po, pg, pc = prev
            line += (math.hypot(g[0] - pg[0], g[1] - pg[1]), math.hypot(o[0] - po[0], o[1] - po[1]), deg(wrap(g[2] - pg[2])), deg(wrap(o[2] - po[2])), deg(wrap(c - pc)))
        prev = (t, o, g, c)
        out.append(line)
    for l in out[-8:]:
        s = '   %6.1f  (%5.2f,%5.2f)  %6.1f  %7.1f' % (l[0], l[1][0], l[1][1], l[2], l[3])
        if len(l) > 4:
            s += ' | %5.2f %5.2f %7.1f %7.1f %7.1f' % l[4:]
        print(s)
