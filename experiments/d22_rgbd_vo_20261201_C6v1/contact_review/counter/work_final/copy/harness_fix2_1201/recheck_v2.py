#!/usr/bin/env python3
"""[Claude-05 12-01] 새 판정(contact_judge)으로 지난 run의 상자 접촉을 다시 계산해 표를 낸다(읽기만, 기존 판정은 바꾸지 않는다).
사용(Q2v7 폴더에서): python3 -B harness_fix2_1201/recheck_v2.py > harness_fix2_1201/CONTACT_RECHECK_V2_table.md"""
import collections
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import run_data  # noqa: E402

KNOWN = {('db1', 1), ('dp4', 2), ('dp5', 1), ('dq6', 1), ('dp16', 1), ('r501', 1), ('rv02', 2)}   # 17:25 재계산의 접촉 7건
count = collections.Counter()
contacts, nodata = set(), []
print('| run | 상자 | 상태 | 외곽 최소 [m] | 중심 최소 [m] | 사유 |')
print('|---|---|---|---|---|---|')
for run in sorted(Path('.').glob('*/runs/*')):
    rows, why = run_data.judge_run(run)
    if not rows:
        if run_data.box_plan(run) or why != 'NO_OBSTACLE_JSON':
            nodata.append('%s (%s)' % (run, why))
        continue
    for n, r, _ in rows:
        count[r['status']] += 1
        if r['status'] == 'CONTACT':
            contacts.add((run.name.split('_')[0], n))
        print('| %s | %d | %s | %s | %s | %s |' % (run, n, r['status'], '-' if r['separation_m'] is None else '%.4f' % r['separation_m'],
              '-' if r['center_m'] is None else '%.3f' % r['center_m'], r['reason'] or ''))
print()
print('## 합계')
print('- 상자 %d건: %s' % (sum(count.values()), ', '.join('%s %d' % kv for kv in sorted(count.items()))))
print('- 상자 계획인데 상자 기록이 없는 run %d: %s' % (len(nodata), '; '.join(nodata)))
print('- 접촉 %d건. 17:25의 7건에 없는 것: %s / 7건 중 이번에 없는 것: %s' % (len(contacts), sorted(contacts - KNOWN) or '없음', sorted(KNOWN - contacts) or '없음'))
