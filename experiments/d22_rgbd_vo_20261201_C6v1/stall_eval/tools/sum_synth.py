#!/usr/bin/env python3
"""eval_synth 결과 요약. 사용: python3 -s -B tools/sum_synth.py runs/<eval_synth 폴더>"""
import json, sys
from collections import defaultdict
from pathlib import Path
import numpy as np

d = Path(sys.argv[1])
V = ['V0', 'Voff', 'V1', 'V2', 'V3', 'R', 'ALL']
M = json.loads((d / 't4_move.json').read_text())
print('Voff≠V0 (이동):', sum(r['res']['V0']['latch'] != r['res']['Voff']['latch'] for r in M), '/', len(M))
print('\n[T4 이동 중 래치] 건수/전체 (정상 이동이므로 모두 오작동). fail-safe 는 괄호')
for key in ('env', 'noise', 'kind'):
    vals = sorted({(r[key], r['v']) if key == 'kind' else r[key] for r in M}, key=str)
    print(key.ljust(18) + ''.join(v.rjust(9) for v in V))
    for x in vals:
        rows = [r for r in M if ((r['kind'], r['v']) if key == 'kind' else r[key]) == x]
        print(('%s (n=%d)' % (x, len(rows))).ljust(18) + ''.join(('%d%s' % (sum(r['res'][v]['latch'] is not None for r in rows),
              '(%d)' % f if (f := sum(r['res'][v]['failsafe'] is not None for r in rows)) else '')).rjust(9) for v in V))
print('합계'.ljust(18) + ''.join(str(sum(r['res'][v]['latch'] is not None for r in M)).rjust(9) for v in V))
print('ALL 래치 사유:', dict(__import__('collections').Counter(r['res']['ALL']['cause'] for r in M if r['res']['ALL']['latch'] is not None)))
for v in ('V2', 'V3'):
    print(v, '래치 사유:', dict(__import__('collections').Counter(r['res'][v]['cause'] for r in M if r['res'][v]['latch'] is not None)))
print('V0 에 없던 V3 오작동:', sum(r['res']['V0']['latch'] is None and r['res']['V3']['latch'] is not None for r in M))

S = json.loads((d / 't4_stall.json').read_text())
print('\n[T4 걸림] 5 s 미감지 % / 지연 p50·p95·max [s] / 걸림 전 래치')
def line(rows, v):
    ds = [r['res'][v]['delay'] for r in rows]
    early = sum(x is not None and x < -0.001 for x in ds)
    hit = np.array([x for x in ds if x is not None and 0 <= x <= 5.0])
    return '%5.1f%% %s e%d' % (100 * (1 - len(hit) / max(len(rows) - early, 1)) if len(rows) > early else float('nan'),
                               '%.2f/%.2f/%.2f' % (np.median(hit), np.percentile(hit, 95), hit.max()) if hit.size else '-', early)
for keys in (('kind', 'wheel'), ('env', 'wheel'), ('noise', 'wheel')):
    for x in sorted({tuple(r[k] for k in keys) for r in S}, key=str):
        rows = [r for r in S if tuple(r[k] for k in keys) == x]
        print(str(x).ljust(24), 'n=%d' % len(rows))
        for v in ('V0', 'V1', 'V2', 'V3', 'ALL'):
            print('     %-4s %s' % (v, line(rows, v)))
later = lambda v: sum(1 for r in S if (a := r['res']['V0']['delay']) is not None and a >= 0 and ((b := r['res'][v]['delay']) is None or b > a + 0.021))
print('V0보다 늦거나 놓친 걸림:', {v: later(v) for v in V[1:]})
print('fail-safe:', {v: sum(r['res'][v]['failsafe'] is not None for r in S) for v in V})
