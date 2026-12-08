#!/usr/bin/env python3
"""[Claude-06] 지난 run에서 run_data의 끝 시각 뒤 이동, 상자 요청-기록 수, V2 표 대조(d7 읽기만)."""
import json, math, sys
from pathlib import Path
W = Path.cwd(); sys.path.insert(0, str(W / 'copy/harness_fix2_1201'))
import run_data
D7 = Path('../../../../d7_c05_stall_restore_cliff_20261130_Q2v7').resolve()
after = []; lost = []; res = {}
for run in sorted(D7.glob('*/runs/*')):
    req = list(run.glob('ctl/box*.request'))
    rows, why = run_data.judge_run(run)
    if req and rows and len(req) != len(rows): lost.append((run.name, len(req), len(rows)))
    if not rows: continue
    end = run_data.end_time(run); gt = run_data.J.read_gt(run / 'gt.csv')[0]
    q = [r for r in gt if r[0] > end]
    mv = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(q, q[1:]))
    after.append((mv, (q[-1][0] - end) if q else 0.0, '%s/%s' % (run.parts[-3], run.name)))
    for n, r, _ in rows: res[('%s/%s' % (run.parts[-3], run.name), n)] = (r['status'], r['separation_m'])
mine = {(r['run'], r['n']): r['m1'] for r in json.load(open('../../rows.json'))}
mine.update({('automap_v65/am1_cycles_20261130', 1): .0281, ('automap_v65/am3_obs_base_20261130', 1): .0504, ('automap_v65/am4_obs_wide_20261130', 1): .2009})
cnt = {}
for s, _ in res.values(): cnt[s] = cnt.get(s, 0) + 1
print('run_data 판정 상자', len(res), cnt)
bad = [(k, v, mine[k]) for k, v in res.items() if (mine[k] <= .005) != (v[0] == 'CONTACT') or (v[1] is not None and abs(v[1] - mine[k]) > .006)]
print('내 재계산과 불일치', bad)
print('끝 시각 뒤 gt 이동 최대 3건 (m, 남은 s, run)', [(round(a, 3), round(b, 1), c) for a, b, c in sorted(after, reverse=True)[:3]])
print('상자 요청 수 != 기록 수', lost)
