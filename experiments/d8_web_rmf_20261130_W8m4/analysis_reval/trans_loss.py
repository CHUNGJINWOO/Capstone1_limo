#!/usr/bin/env python3
"""[Claude-04] 읽기 전용(시뮬): 10 s 구간마다 참값 병진 거리(경로)와 LiDAR odom 병진 거리, 지도 위치 오차 증가를 센다.
특정 구역에서 odom이 이동을 놓치는지 본다. 사용: python3 -B trans_loss.py <reval_v85 폴더>"""
import bisect, json, math, sys
from pathlib import Path

ROOT = Path(sys.argv[1])
for run in sorted((ROOT / 'runs').iterdir()):
    if not (run / 'cli_save' / 'before.json').is_file():
        continue
    load = lambda n: [[float(v) for v in x.split(',')][:4] for x in (run / n).read_text().split()]
    gt, od = load('gt.csv'), load('odom_lidar.csv')
    gk, ok = [r[0] for r in gt], [r[0] for r in od]
    near = lambda a, k, t: a[min(bisect.bisect_left(k, t), len(a) - 1)]
    pose = []
    for x in (run / 'driver_topics.jsonl').read_text().splitlines():
        d = json.loads(x)
        if d['topic'] == 'gate' and (d['data'].get('localization') or {}).get('pose'):
            pose.append((d['t'], d['data']['localization']['pose']))
    states = {}
    for x in (run / 'automap_gate_log.jsonl').read_text().splitlines():
        e = json.loads(x)
        if e.get('type') == 'mapping':
            states.setdefault(e['state'], e['gate_t_wall'])
    t0, t = states['RUNNING'], states['RUNNING']
    pk = [p[0] for p in pose]
    err = lambda s: (lambda p, g: math.hypot(p[0] - g[1], p[1] - g[2]))(pose[min(bisect.bisect_left(pk, s), len(pose) - 1)][1], near(gt, gk, s))
    loss = []
    while t + 10 <= pose[-1][0]:
        a, b = near(gt, gk, t), near(gt, gk, t + 10)
        c, d = near(od, ok, t), near(od, ok, t + 10)
        g, o = math.hypot(b[1] - a[1], b[2] - a[2]), math.hypot(d[1] - c[1], d[2] - c[2])
        if g - o > 0.4:
            loss.append('t%3.0f gt %.2f odom %.2f maperr %.2f->%.2f at(%.1f,%.1f)->(%.1f,%.1f)' % (t - t0, g, o, err(t), err(t + 10), a[1], a[2], b[1], b[2]))
        t += 10
    print(run.name[:16].ljust(16), 'intervals with odom short by >0.4 m:', len(loss))
    for l in loss:
        print('     ' + l)
