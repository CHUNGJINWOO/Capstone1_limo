#!/usr/bin/env python3
"""eval_real 결과 요약(cases.jsonl 이 있으면 끝난 사례까지). 사용: python3 -s -B tools/sum_real.py runs/<eval_real 폴더>"""
import json
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

d = Path(sys.argv[1])
rows = [json.loads(x) for n in ('cases.jsonl', 'cases_fill.jsonl') if (d / n).exists() for x in (d / n).read_text().splitlines() if x.endswith('}')]
info = json.loads((d / 'info.json').read_text())
print('끝난 사례', len(rows), Counter((r['test'], r['group']) for r in rows))
bad = [r for r in rows if any(not x['armed'] for x in r['res'].values())]
print('무장 전 종료(무효) 사례', len(bad), Counter((r['test'], r['bag'], v, x['fs_why']) for r in bad for v, x in r['res'].items() if not x['armed']).most_common(6))
both = [r for r in rows if 'Voff' in r['res']]
print('Voff≠V0 (래치·fail-safe 시각):', sum((r['res']['V0']['latch'], r['res']['V0']['failsafe']) != (r['res']['Voff']['latch'], r['res']['Voff']['failsafe']) for r in both), '/', len(both))


def stat(rs, v):
    """유효(무장) 사례만. onset 전 래치(early)·fail-safe 는 따로 세고 미감지 분모에서 뺀다."""
    n = early = fs = miss = 0
    hit = []
    for r in rs:
        x = r['res'][v]
        if not x['armed']:
            continue
        onset = 102.0 if r['test'] != 'T1b' else 105.0
        if x['latch'] is not None and x['latch'] < onset - 1e-3:
            early += 1
        elif x['latch'] is not None and x['latch'] - onset <= 5.0:
            hit.append(x['latch'] - onset)
        elif x['failsafe'] is not None and x['failsafe'] - onset <= 5.0:
            fs += 1
        else:
            miss += 1
    n = len(hit) + miss
    h = np.array(hit)
    return '평가 %4d 미감지 %5.1f%% 지연 %s | 걸림 전 래치 %d, fail-safe %d' % (
        n, 100 * miss / n if n else float('nan'),
        '%.2f/%.2f/%.2f' % (np.median(h), np.percentile(h, 95), h.max()) if h.size else '-', early, fs)


for test in ('T1a', 'T1b', 'T3'):
    for group in ('still', 'assumed'):
        sub = [r for r in rows if r['test'] == test and r['group'] == group]
        if not sub:
            continue
        for wheel in ('spin', 'stalled'):
            rs = [r for r in sub if r['wheel'] == wheel]
            print('\n== %s %s 바퀴=%s (%d 사례, 기록 %d)' % (test, group, wheel, len(rs), len({r['bag'] for r in rs})))
            for v in rs[0]['res']:
                print('  %-4s %s' % (v, stat(rs, v)))
            V0 = lambda r: r['res']['V0']
            on = 102.0 if test != 'T1b' else 105.0
            later = {v: sum(1 for r in rs if V0(r)['latch'] is not None and V0(r)['latch'] >= on - 1e-3 and
                            (r['res'][v]['latch'] is None or r['res'][v]['latch'] > V0(r)['latch'] + 0.021)) for v in rs[0]['res'] if v != 'V0'}
            print('  V0보다 늦거나 놓침:', later)
    sub = [r for r in rows if r['test'] == test]
    if sub:
        print('\n-- %s 기록별 미감지(V0 / V3 또는 R)' % test)
        for bag in sorted({r['bag'] for r in sub}):
            for wheel in ('spin', 'stalled'):
                rs = [r for r in sub if r['bag'] == bag and r['wheel'] == wheel]
                if rs:
                    b = 'R' if test == 'T3' else 'V3'
                    print('  %-16s %-8s V0 %s\n  %-25s %-3s %s' % (bag, wheel, stat(rs, 'V0'), '', b, stat(rs, b)))
        lab = defaultdict(float)
        for r in sub:
            if not r['res'].get('ALL', {}).get('armed'):
                continue
            for k, x in r['res'].get('ALL', {}).get('labels', {}).items():
                lab[k] += x
        tot = sum(lab.values())
        print('  ALL 표시 라벨(걸림 시작 뒤 ~ 래치/종료, 시간 비율):', {k: round(x / tot, 3) for k, x in sorted(lab.items())})
    if test == 'T3':
        for wz in (0.3, 0.5):
            rs = [r for r in sub if abs(r['wz']) == wz]
            if rs:
                print('  |wz|=%.1f R: %s' % (wz, stat(rs, 'R')))

for r in rows:
    for v, x in r['res'].items():
        on = 102.0 if r['test'] != 'T1b' else 105.0
        if x['armed'] and x['latch'] is not None and x['latch'] < on - 1e-3:
            print('걸림 전 래치:', r['test'], r['bag'], r.get('mbag'), r.get('ma'), r['wheel'], v, round(x['latch'] - on, 2), x['cause'])
S = json.loads((d / 'streams.json').read_text())
print('\n== T2 / T2m 연속 재생')
for mode in ('real', 'manual'):
    for bag in sorted({s['bag'] for s in S if s['mode'] == mode}):
        print('--', mode, bag)
        for s in [s for s in S if s['mode'] == mode and s['bag'] == bag]:
            e = s['exposure']
            cmd_s = e['fwd'] + e['rot']
            lat = [x for x in s['events'] if x['type'] == 'latch']
            fs = [x for x in s['events'] if x['type'] == 'failsafe']
            print('  %-4s 무장 %6.1f s, 전진명령 %6.1f s, 회전명령 %5.1f s | 래치 %d %s | fail-safe %d %s' % (
                s['variant'], e['armed'], e['fwd'], e['rot'], len(lat), dict(Counter(x['why'] for x in lat)), len(fs), dict(Counter(x['why'] for x in fs))))
            if s['variant'] == 'ALL':
                tot = sum(e['labels'].values())
                if tot:
                    print('       ALL 표시(명령 중):', {k: round(x / tot, 3) for k, x in sorted(e['labels'].items())})
                for x in s['events']:
                    print('       ', x)
            elif s['variant'] in ('V0', 'V3', 'R'):
                for x in lat[:12]:
                    print('       ', x)

print('\n== 센서 공백(>0.38 s) — 분리 자료')
for k, v in info.items():
    g = v.get('gaps', {})
    for kind, x in g.items():
        if kind == 'rot_cmd':
            print('  %-14s 회전 명령 %s' % (k, x))
        elif x['over_038']:
            print('  %-14s %-12s %4.0f s 중 %d회, 초과 합 %.2f s, 최대 %.2f s' % (k, kind, x['dur'], x['over_038'], x['excess_s'], x['max']))
    if g and not any(x.get('over_038') for kk, x in g.items() if kk != 'rot_cmd'):
        print('  %-14s 0.38 s 초과 공백 없음 (%s)' % (k, ','.join(sorted({kk.split('_')[0] for kk in g if kk != 'rot_cmd'}))))
