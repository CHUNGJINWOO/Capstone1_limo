#!/usr/bin/env python3
"""[Claude-04] 읽기 전용(시뮬): 지도 자세와 참값의 위치 오차 시계열(10 s 간격)과 그때의 odom 누적 위치 오차·map←odom 보정.
사용: python3 -B pos_trace.py <reval_v85 폴더> rv07 rv13"""
import bisect, json, math, sys
from pathlib import Path

ROOT = Path(sys.argv[1])
wrap = lambda a: math.atan2(math.sin(a), math.cos(a))
for run in sorted((ROOT / 'runs').iterdir()):
    if run.name[:4] not in sys.argv[2:]:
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
    nxt = 0
    print(run.name, ' t | map-gt pos(m) yaw(deg) | odom-gt pos(m) yaw(deg) | gt xy')
    for x in (run / 'driver_topics.jsonl').read_text().splitlines():
        d = json.loads(x)
        p = (d['data'].get('localization') or {}).get('pose') if d['topic'] == 'gate' else None
        if not p or d['t'] < t0 + nxt:
            continue
        nxt += 10
        o, g = near(od, ok, d['t']), near(gt, gk, d['t'])
        print('  %4.0f | %5.2f %7.1f | %5.2f %7.1f | (%5.2f,%5.2f)' % (d['t'] - t0, math.hypot(p[0] - g[1], p[1] - g[2]), math.degrees(wrap(p[2] - g[3])),
              math.hypot(o[1] - g[1], o[2] - g[2]), math.degrees(wrap(o[3] - g[3])), g[1], g[2]))
