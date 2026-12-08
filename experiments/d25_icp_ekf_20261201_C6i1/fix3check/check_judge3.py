#!/usr/bin/env python3
"""[Claude-06] harness_fix3 contact_judge를 d22 반례(cases_v2)·추가 입력·지난 상자 95건에 적용(d7 읽기만)."""
import json, math, sys, tempfile
from collections import Counter
from pathlib import Path
HERE = Path(__file__).resolve().parent
D7 = HERE.parents[1] / 'd7_c05_stall_restore_cliff_20261130_Q2v7'
CT = HERE.parents[1] / 'd22_rgbd_vo_20261201_C6v1/contact_review'
sys.path.insert(0, str(D7 / 'harness_fix3_1201/tests/gazebo'))
import contact_judge as J
bad = []
meta = json.loads((CT / 'counter/cases_v2/cases.json').read_text())
print('## 반례 24 (t1 = 관찰 종료)')
for k, m in meta.items():
    r = J.evaluate(J.read_gt(CT / 'counter/cases_v2' / k / 'gt.csv'), (0, 0), 0.15, m['t_box'], m['t_end'])
    v = 'PASS' if J.check_ok(r) else 'FAIL'
    if v != m['expect']:
        bad.append(k); print('  기대와 다름', k, m['expect'], v, r['status'], r.get('reason'), r.get('separation_m'))
print('  다름', len(bad))
W = Path(sys.argv[1]); W.mkdir()
f = lambda t, x, y=0.0, a=0.0: '%.4f,%.4f,%.4f,%.4f,0,0' % (t, x, y, a)
def ev(name, lines, t1=1020.0):
    p = W / (name + '.csv'); p.write_text('\n'.join(lines) + '\n')
    r = J.evaluate(J.read_gt(p), (0, 0), 0.15, 1000.0, t1)
    print('  %-28s %-14s check_ok=%s %s' % (name, r['status'], J.check_ok(r), {o: (v['status'], round(v['separation_m'], 4), round(v['lower_bound_m'], 4)) for o, v in r.get('outlines', {}).items()}))
    return r
print('## 추가')
ev('gap045_near', [f(1000 + i * 0.05, -0.31) for i in range(401) if not 200 < i < 209])
ev('still_far_0.05', [f(1000 + i * 0.02, -0.15 - 0.163 - 0.05) for i in range(1001)])
ev('sim_only_clear_real_contact', [f(1000 + i * 0.02, -0.15 - 0.159 - 0.012 + 0.0) for i in range(1001)])
ev('real_only_clear_side', [f(1000 + i * 0.02, 0.0, -0.15 - 0.115 - 0.008, 0.0) for i in range(1001)])
ev('moving_0.02_dt0.02', [f(1000 + i * 0.02, -0.15 - 0.163 - 0.02, -0.4 + 0.0016 * i) for i in range(501)], 1010.0)
ev('moving_0.02_dt0.1', [f(1000 + i * 0.1, -0.15 - 0.163 - 0.02, -0.4 + 0.008 * i) for i in range(101)], 1010.0)
ev('still_pose_hides_gap', [f(1000 + i * 0.02, -0.15 - 0.163 - 0.02) for i in range(501) if not 200 < i < 223], 1010.0)
print('## 지난 상자')
sys.path.insert(0, str(HERE))
cnt = Counter(); mine = {(r['run'], r['n']): r['m1'] for r in json.loads((CT / 'rows.json').read_text())}
diff = []
import run_data_fix3_copy as run_data
sys.path.insert(0, str(D7 / 'harness_fix3_1201'))
for o in sorted(D7.glob('*/runs/*/obstacle.json')):
    run = o.parent; name = '%s/%s' % (run.relative_to(D7).parts[0], run.name)
    j = json.loads(o.read_text())
    if 'boxes' not in j:
        continue
    gt = J.read_gt(run / 'gt.csv'); end = run_data.end_time(run)
    for b in j['boxes']:
        r = J.evaluate(gt, b['xy'], 0.15, b['t'], end) if end else {'status': 'DATA_INVALID', 'outlines': {}}
        s = r.get('outlines', {}).get('sim', {})
        cnt[('전체', r['status'])] += 1; cnt[('sim', s.get('status'))] += 1
        m = mine[(name, b['n'])]
        if s and ((m <= 0.005) != (s['status'] == 'CONTACT') or abs(s['separation_m'] - m) > 0.006):
            diff.append((name, b['n'], s['status'], s['separation_m'], m))
        if r['status'] not in ('CLEAR', 'CONTACT'):
            print(' ', name, b['n'], r['status'], {o: (v['status'], round(v['separation_m'], 4), round(v['lower_bound_m'], 4)) for o, v in r.get('outlines', {}).items()}, '내 M1', round(m, 4))
print(' ', dict(cnt)); print('  내 sim 재계산과 불일치', diff)
