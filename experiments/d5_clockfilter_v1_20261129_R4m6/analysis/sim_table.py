"""clock_sim 결과 요약. 사용: sim_table.py <결과.json>"""
import collections
import json
import sys

d = json.load(open(sys.argv[1]))
agg = collections.defaultdict(lambda: collections.defaultdict(float))
for r in d['results']:
    a = agg[(r['class'], r['candidate'])]
    for k in ('escape_ok', 'escape_all', 'masked_s_total', 'unsafe_s_total'):
        a[k] += r[k]
    a['masked_longest'] = max(a['masked_longest'], r['masked_longest_s'])
    a['unsafe_longest'] = max(a['unsafe_longest'], r['unsafe_longest_s'])
    a['scenarios'] += 1
print('| 분류 | 후보 | 시나리오 | 상한 이탈(ok 중) | 상한 이탈(전체) | 가림 합계 s | 가림 최장 s | unsafe 합계 s | unsafe 최장 s |')
print('|---|---|---|---|---|---|---|---|---|')
for (c, k), v in sorted(agg.items()):
    print('| %s | %s | %d | %d | %d | %.1f | %.1f | %.1f | %.1f |' % (c, k, v['scenarios'], v['escape_ok'], v['escape_all'], v['masked_s_total'],
          v['masked_longest'], v['unsafe_s_total'], v['unsafe_longest']))
print()
print('| 정상 시나리오 | 후보 | 정상 도달(seed) | 첫 정상 s(p50) | 소비 측 정상 비율 | 감시기 정상 비율 | 래치(seed) |')
print('|---|---|---|---|---|---|---|')
for r in d['results']:
    if r['class'] == 'healthy':
        print('| %s | %s | %d/%d | %s | %.2f | %.2f | %d |' % (r['scenario'], r['candidate'], r['ever_ok'], r['seeds'], r['first_ok_s_p50'],
              r['avail_mean'], r['monitor_ok_mean'], r['latched_runs']))
