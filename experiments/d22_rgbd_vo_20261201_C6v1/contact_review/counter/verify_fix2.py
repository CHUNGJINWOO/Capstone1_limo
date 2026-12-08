#!/usr/bin/env python3
"""[Claude-06] 보완 판정(harness_fix2_1201/tests/gazebo/contact_judge.py)을 반례와 지난 실자료로 확인. d7은 읽기만.
사용: python3 -s -B verify_fix2.py <새 작업 폴더>  (폴더는 없어야 한다)"""
import ast, hashlib, json, math, sys
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
exec((HERE.parent / 'recompute.py').read_text().split("claimed = {}")[0].replace('Path(__file__).resolve().parents[2]', 'HERE.parents[2]'))
JP = D7 / 'harness_fix2_1201/tests/gazebo/contact_judge.py'
sys.path.insert(0, str(JP.parent))
import contact_judge as J
W = Path(sys.argv[1]); W.mkdir()
print('contact_judge sha256', hashlib.sha256(JP.read_bytes()).hexdigest()[:12])

def run(path, box, t0, t1, half=0.15):
    try:
        r = J.evaluate(J.read_gt(path), box, half, t0, t1)
        return ('PASS' if J.check_ok(r) else 'FAIL'), r
    except Exception as e:
        return 'EXC', {'status': type(e).__name__, 'reason': str(e)[:80], 'separation_m': None}

bad = []
def row(name, expect, v, r, note=''):
    miss = v != expect
    if miss: bad.append(name)
    print('%-30s 기대 %s 결과 %-4s %s %s %s %s %s' % (name, expect, v, '<<' if miss else '', r['status'], r.get('reason') or '', '' if r.get('separation_m') is None else round(r['separation_m'], 4), note))

print('## A. 준비해 둔 반례 24건 (t1 = 관찰 종료)')
meta = json.loads((HERE / 'cases_v2/cases.json').read_text())
for k, m in meta.items():
    v, r = run(HERE / 'cases_v2' / k / 'gt.csv', (0, 0), m['t_box'], m['t_end'])
    row(k, m['expect'], v, r)
C = (HERE / 'cases_v2/ok_clear/gt.csv').read_text().split('\n')[:-1]
K = (HERE / 'cases_v2/ok_touch/gt.csv').read_text().split('\n')[:-1]
T0, T1 = 1000.0, 1020.0
def put(name, lines, tail='\n'):
    p = W / (name + '.csv'); p.write_text('\n'.join(lines) + tail); return p

print('## B. 보완본 형식에 맞춘 추가 반례')
ok = put('ok', C)
extra = [
    ('missing_file', 'FAIL', W / 'nofile.csv', (0, 0), T0, T1),
    ('nan_box', 'FAIL', ok, (float('nan'), 0), T0, T1),
    ('none_box', 'FAIL', ok, None, T0, T1),
    ('nan_t0', 'FAIL', ok, (0, 0), float('nan'), T1),
    ('inf_t1', 'FAIL', ok, (0, 0), T0, float('inf')),
    ('t1_before_t0', 'FAIL', ok, (0, 0), T0, T0 - 1),
    ('time_backward', 'FAIL', put('back', C[:100] + [C[50]] + C[100:]), (0, 0), T0, T1),
    ('blank_line_mid', 'FAIL', put('blank', C[:100] + [''] + C[100:]), (0, 0), T0, T1),
    ('partial_tail_after_full', 'PASS', put('tail_ok', C + ['1020.05,-0.6'], ''), (0, 0), T0, T1),
    ('partial_tail_cut', 'FAIL', put('tail_cut', C[:100] + ['1005.00,-0.6'], ''), (0, 0), T0, T1),
    ('gap_0.51', 'FAIL', put('g51', C[:160] + C[170:]), (0, 0), T0, T1),
    ('end_early_0.55', 'FAIL', put('end', C[:-11]), (0, 0), T0, T1),
    ('start_late_0.55', 'FAIL', put('start', C[11:]), (0, 0), T0, T1),
    ('frozen_stamp_from_mid', 'FAIL', put('frz', C[:200] + ['%s,%s' % (C[199].split(',')[0], l.split(',', 1)[1]) for l in C[200:]]), (0, 0), T0, T1),
]
for n, e, p, b, a, z in extra:
    v, r = run(p, b, a, z); row(n, e, v, r)

print('## C. 문턱 안쪽의 남는 경우(요구 사항 밖; 기대는 이상적 판정)')
f = lambda t, x, y=0.0, a=0.0: '%.4f,%.4f,%.4f,%.4f,0,0' % (t, x, y, a)
hid = [f(T0 + i * 0.05, -0.31) for i in range(401) if not 200 < i < 209]      # 0.45 s 공백 동안 -0.31→(접촉)→-0.31
v, r = run(put('gap045', hid), (0, 0), T0, T1); row('gap_0.45_hidden_motion', 'FAIL', v, r, '공백 안 이동은 자료에 없음(0.015 m 여유 표본만)')
jump = list(C); jump[200] = f(T0 + 10, -3.0)
v, r = run(put('jump', jump), (0, 0), T0, T1); row('position_jump_1sample', 'FAIL', v, r, '위치 순간 이동 2.4 m')
v, r = run(HERE / 'cases_v2/cut_clear/gt.csv', (0, 0), T0, None); row('cut_clear_t1_None', 'FAIL', v, r, 't1 생략 호출')
print('## D. check_ok / boxes_ok')
for d, e in ((None, False), ({}, False), ({'status': 'CLEAR'}, False), ({'status': 'CLEAR', 'separation_m': float('nan')}, False),
             ({'status': 'CLEAR', 'separation_m': float('inf')}, False), ({'status': 'CLEAR', 'separation_m': 0.01}, False),
             ({'status': 'NEAR', 'separation_m': 0.5}, False), ({'status': 'CLEAR', 'separation_m': 0.02}, True)):
    g = J.check_ok(d); print(d, '->', g, '' if g == e else '<<');  g == e or bad.append('check_ok %r' % d)
c = {'status': 'CLEAR', 'separation_m': 0.02}
for d, e in (([], False), (None, False), ([c], True), ([c, {'status': 'DATA_INVALID', 'separation_m': None}], False), ([c, {'status': 'NOT_APPROACHED', 'separation_m': None}], False)):
    g = J.boxes_ok(d); print('boxes', len(d or []), '->', g, '' if g == e else '<<'); g == e or bad.append('boxes_ok')

print('## E. 지난 실자료 (창 t1 = 마지막 관찰 표본 시각, 전체 t1 = result 저장 시각과 마지막 gt 중 이른 것)')
mine = {(r['run'], r['n']): r['m1'] for r in json.load(open(HERE.parent / 'rows.json'))}
items = []
for o in sorted(D7.glob('*/runs/*/obstacle.json')):
    run_ = o.parent; name = '%s/%s' % (run_.relative_to(D7).parts[0], run_.name); j = json.loads(o.read_text())
    if 'boxes' in j:
        for b in j['boxes']: items.append((name, b['n'], run_, b['xy'], b['t'], b['t'] + b['watch'][-1]['t'] if b.get('watch') else None, mine[(name, b['n'])]))
    else:
        am = {'am1': 0.0281, 'am3': 0.0504, 'am4': 0.2009}[run_.name[:3]]
        items.append((name, 1, run_, j['box_map_xy'], j['spawned_t'], None, am))
cnt = {}; mism = []; inval = []
for name, n, run_, xy, t0, tw, m in items:
    gt = J.read_gt(run_ / 'gt.csv')
    last = gt[0][-1][0] if gt[0] else None
    res = max(p.stat().st_mtime for p in run_.glob('result_*.json'))
    for kind, t1 in (('전체', min(res, last) if last else None), ('창', tw)):
        if kind == '창' and tw is None: continue
        r = J.evaluate(gt, xy, 0.15, t0, t1)
        cnt[(kind, r['status'])] = cnt.get((kind, r['status']), 0) + 1
        if r['status'] == 'DATA_INVALID': inval.append((kind, name, n, r['reason']))
        if kind == '전체':
            want = 'CONTACT' if m <= 0.005 else 'NEAR' if m <= 0.01 else None
            if (want and r['status'] != want) or (not want and r['status'] in ('CONTACT', 'NEAR')) or (r['separation_m'] is not None and abs(r['separation_m'] - m) > 0.006):
                mism.append((name, n, r['status'], r['separation_m'], m))
            if r['status'] != 'CLEAR': print('  전체', name, n, r['status'], None if r['separation_m'] is None else round(r['separation_m'], 4), '내 M1', round(m, 4))
print('상자', len(items), cnt); print('DATA_INVALID', inval); print('내 재계산과 불일치', mism)
print('\n## 기대와 다른 항목', len(bad), bad)
