#!/usr/bin/env python3
"""맵핑 결과 요약: 이동 거리, 지도 성장, 목표 결과, Gate 상태 전이, Watchdog 트립. 사용: s0_motion_report.py <결과> <run>"""
import json, math, re, sys
res, run = sys.argv[1], sys.argv[2]
rows = [json.loads(l) for l in open(f'{res}/observe.jsonl')]
r = [x for x in rows if x.get('truth')]
d = sum(math.dist(a['truth'][:2], b['truth'][:2]) for a, b in zip(r, r[1:]))
maps = [x['map'] for x in rows if x.get('map')]
print('distance %.2f m | map free %s -> %s | occ %s' % (d, maps[0]['free'] if maps else None, maps[-1]['free'] if maps else None, maps[-1]['occ'] if maps else None))
gates = [x['gate']['state'] for x in rows if 'gate' in x]
import collections
print('gate transitions', dict(collections.Counter(gates)))
for l in open(f'{res}/steps.jsonl'):
    x = json.loads(l)
    if 'worker_after_explore' in x:
        w = x['worker_after_explore']; print('worker', {k: w.get(k) for k in ('status', 'detail', 'goal_outcomes', 'attempted_goals', 'stop_reason')})
trips = [l.split('MOTION_WATCHDOG ')[1].strip() for l in open(f'{run}/sup_logs/stack.0.log') if 'MOTION_WATCHDOG' in l]
print('watchdog', trips)
