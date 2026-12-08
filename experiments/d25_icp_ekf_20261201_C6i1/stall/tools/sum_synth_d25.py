#!/usr/bin/env python3
"""[d25] eval_synth 요약. 사용: python3 -I tools/sum_synth_d25.py runs/<폴더>"""
import json, sys
from collections import Counter
from pathlib import Path
d = Path(sys.argv[1])
V = [v for v in ['V6S1', 'OFF', 'H', 'HB', 'HS', 'H1', 'HB1'] if v in json.loads((Path(sys.argv[1]) / 't4_move.json').read_text())[0]['res']]
M = json.loads((d / 't4_move.json').read_text()); S = json.loads((d / 't4_stall.json').read_text()); T5 = json.loads((d / 't5.json').read_text())
med = lambda a: sorted(a)[len(a) // 2]
print('OFF≠V6S1: 이동', sum(r['res']['V6S1']['latch'] != r['res']['OFF']['latch'] for r in M), '/', len(M), '걸림', sum(r['res']['V6S1']['latch'] != r['res']['OFF']['latch'] for r in S), '/', len(S))
print('\n[이동 중 래치 = 오작동]  env×noise 별 건수')
print('조건'.ljust(22) + ''.join(v.rjust(8) for v in V))
for key in ('noise', 'env'):
    for x in sorted({r[key] for r in M}, key=str):
        g = [r for r in M if r[key] == x]
        print(('%s=%s n=%d' % (key, x, len(g))).ljust(22) + ''.join(str(sum(r['res'][v]['latch'] is not None for r in g)).rjust(8) for v in V))
print('합계 n=%d' % len(M), ''.join(str(sum(r['res'][v]['latch'] is not None for r in M)).rjust(8) for v in V))
for v in V[2:]:
    print(v, '추가 오작동(V6S1에 없던 것):', sum(r['res']['V6S1']['latch'] is None and r['res'][v]['latch'] is not None for r in M), Counter((r['env'], r['res'][v]['cause']) for r in M if r['res']['V6S1']['latch'] is None and r['res'][v]['latch'] is not None).most_common(8))
print('\n[걸림] 5 s 미감지 % (지연 중앙/p95 s), 걸림 전 래치 e')
def line(rows, v):
    ds = [r['res'][v]['delay'] for r in rows]; early = sum(x is not None and x < -0.001 for x in ds)
    hit = sorted(x for x in ds if x is not None and 0 <= x <= 5.0); n = len(rows) - early
    return '%5.1f%% (%s) e%d' % (100 * (1 - len(hit) / n) if n else float('nan'), '%.2f/%.2f' % (med(hit), hit[int(0.95 * (len(hit) - 1))]) if hit else '-', early)
for wheel in ('spin', 'stalled'):
    for noise in sorted({r['noise'] for r in S}):
        g = [r for r in S if r['wheel'] == wheel and r['noise'] == noise]
        print('바퀴=%s σ=%.3f n=%d' % (wheel, noise, len(g)), ' | '.join('%s %s' % (v, line(g, v)) for v in V if v != 'OFF'))
    for env in ('room', 'corridor', 'doors'):
        g = [r for r in S if r['wheel'] == wheel and r['env'] == env]
        print('바퀴=%s env=%s n=%d' % (wheel, env, len(g)), ' | '.join('%s %s' % (v, line(g, v)) for v in V if v != 'OFF'))
for v in V[2:]:
    print(v, 'V6S1보다 늦거나 놓친 걸림:', sum(1 for r in S if (a := r['res']['V6S1']['delay']) is not None and a >= 0 and ((b := r['res'][v]['delay']) is None or b > a + 0.021)))
print('\n[각본 T5]')
for n, r in T5:
    print('  %-44s' % n[:44], ' | '.join('%s %s' % (v, ('L%.2f' % r[v]['latch']) if r[v]['latch'] is not None else ('FS' if r[v]['failsafe'] is not None else '-')) for v in V if v != 'OFF'))
