#!/usr/bin/env python3
"""[d25] eval_real 요약. 사용: python3 -I tools/sum_real_d25.py runs/<폴더>"""
import json, sys
from collections import Counter
from pathlib import Path
d = Path(sys.argv[1])
rows = [json.loads(x) for x in (d / 'cases.jsonl').read_text().splitlines() if x.endswith('}')]
ALL = sorted({v for r in rows for v in r['res']})
incomplete = [r for r in rows if r.get('missing')]
if incomplete:
    print('변형이 빠진 사례 %d건은 비교에서 제외(성공으로 세지 않음):' % len(incomplete), Counter(v for r in incomplete for v in r['missing']))
rows = [r for r in rows if not r.get('missing')]
V = [v for v in ['V6S1', 'H', 'HB', 'HS', 'H1', 'HB1'] if v in ALL]
print('끝난 사례', len(rows), Counter((r['test'], r['group'], r.get('noise', 0)) for r in rows))
both = [r for r in rows if 'OFF' in r['res']]
print('OFF≠V6S1:', sum((r['res']['V6S1']['latch'], r['res']['V6S1']['failsafe']) != (r['res']['OFF']['latch'], r['res']['OFF']['failsafe']) for r in both), '/', len(both))
def stat(rs, v):
    miss = early = fs = 0; hit = []
    for r in rs:
        x = r['res'][v]; on = 105.0 if r['test'] == 'T1b' else 102.0
        if not x['armed']: continue
        if x['latch'] is not None and x['latch'] < on - 1e-3: early += 1
        elif x['latch'] is not None and x['latch'] - on <= 5.0: hit.append(x['latch'] - on)
        elif x['failsafe'] is not None and x['failsafe'] - on <= 5.0: fs += 1
        else: miss += 1
    n = len(hit) + miss; hit.sort()
    return '평가 %4d 미감지 %5.1f%% 지연 %s | 걸림 전 래치 %d fs %d' % (n, 100 * miss / n if n else float('nan'),
        '%.2f/%.2f' % (hit[len(hit) // 2], hit[int(.95 * (len(hit) - 1))]) if hit else '-', early, fs)
keys = sorted({(r['test'], r['group'], r.get('noise', 0), r['wheel']) for r in rows})
for k in keys:
    rs = [r for r in rows if (r['test'], r['group'], r.get('noise', 0), r['wheel']) == k]
    print('\n==', k, len(rs), '사례, 기록', len({r['bag'] for r in rs}))
    for v in V:
        print('  %-5s %s' % (v, stat(rs, v)))
    for v in V[1:]:
        on = 105.0 if k[0] == 'T1b' else 102.0
        worse = sum(1 for r in rs if (a := r['res']['V6S1']['latch']) is not None and a >= on - 1e-3 and ((b := r['res'][v]['latch']) is None or b > a + 0.021))
        if worse: print('   %s V6S1보다 늦거나 놓침 %d' % (v, worse))
f = d / 'streams.json'
if f.exists():
    S = json.loads(f.read_text())
    print('\n== 연속 재생(기록 전체, 래치마다 재시작). 래치/failsafe 수, 노출(전진 명령 s)')
    for mode in ('real', 'manual'):
        for v in V:
            g = [s for s in S if s['mode'] == mode and s['variant'] == v]
            if not g: continue
            ev = [(s['bag'], e) for s in g for e in s['events']]
            print('  %-6s %-5s 기록 %d 전진노출 %.0f s | 래치 %d %s | fail-safe %d' % (mode, v, len(g), sum(s['exposure']['fwd'] for s in g),
                  sum(e['type'] == 'latch' for _, e in ev), dict(Counter(e['why'] for _, e in ev if e['type'] == 'latch')), sum(e['type'] == 'failsafe' for _, e in ev)))
        base = {(s['bag'], round(e['t'], 1)) for s in S if s['mode'] == mode and s['variant'] == 'V6S1' for e in s['events'] if e['type'] == 'latch'}
        for v in V[1:]:
            new = [(s['bag'], e) for s in S if s['mode'] == mode and s['variant'] == v for e in s['events'] if e['type'] == 'latch' and not any(b == s['bag'] and abs(t - e['t']) < 3.0 for b, t in base)]
            for bag, e in new:
                print('     새 래치 %s %s %s' % (v, bag, {k: e[k] for k in e if k != 'type'}))
