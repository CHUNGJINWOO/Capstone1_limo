"""link_report.py의 JSON들을 반복별 값이 나란히 보이는 Markdown 표로 만든다. 사용: link_table.py <입력.json>... (표준 출력)"""
import collections
import json
import sys

CONDS = 'normal d5 d15 jit asym spike sustain bw10 bw10aqm sat4 sat4aqm switch loss20 reorder'.split()
g = collections.defaultdict(dict)
for p in sys.argv[1:]:
    for r in json.load(open(p)):
        _, rep, cond, c = r['run'].split('-')[:4]
        g[(cond, c)][rep] = r


def val(v):
    return '–' if v is None else str(v)


def latch(r):
    return val(r.get('latched') and r['latched'][0])


def cell(rs, f):
    return ' / '.join(f(rs[k]) for k in sorted(rs))


print('| 조건 | 후보 | 반복 | 승인 가능 비율 | 최초 가능 [s] | 래치 [s] | RTT p50 [ms] | RTT p95 [ms] | RTT p99 [ms] | 상한 이탈 | 경합 표시 |')
print('|---|---|---|---|---|---|---|---|---|---|---|')
for cond in CONDS:
    for c in ('A', 'C', 'C2', 'AD', 'CD'):
        rs = g.get((cond, c))
        if not rs:
            continue
        cols = [cell(rs, lambda r, k=k: val(r.get(k))) for k in ('ok_ratio', 'first_ok_s')]
        cols.append(cell(rs, latch))
        cols += [cell(rs, lambda r, k=k: val(r.get(k))) for k in ('rtt_p50', 'rtt_p95', 'rtt_p99', 'bound_escapes')]
        cols.append(cell(rs, lambda r: '예' if r.get('contended') else '아니오'))
        print('| %s | %s | %s | %s |' % (cond, c, ','.join(sorted(rs)), ' | '.join(cols)))
