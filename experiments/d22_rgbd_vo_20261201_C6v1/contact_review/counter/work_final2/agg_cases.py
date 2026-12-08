#!/usr/bin/env python3
"""[Claude-06] 드라이버 해시 확인과 집계(run_data·aggregate) 반례. 복사본만 사용. 사용(work_final에서): python3 -s -B agg_cases.py"""
import ast, json, math, shutil, subprocess, sys
from pathlib import Path
W = Path.cwd(); H = W / 'copy/harness_fix2_1201'; sys.path.insert(0, str(H))
import run_data
print('## F. 실행 전 해시 확인(verify_harness)')
def vh(root):
    p = subprocess.run([sys.executable, '-I', str(H / 'verify_harness.py'), str(root)], capture_output=True, text=True)
    return p.returncode, p.stdout.strip().split('\n')[-1]
print('정확한 사본', vh(H), '(기대 0)')
for name, edit in (('fix1_driver', lambda r: shutil.copyfile(H.parent / 'harness_fix_1201/tests/gazebo/automap_driver.py', r / 'tests/gazebo/automap_driver.py')),
                   ('fix1_judge', lambda r: shutil.copyfile(H.parent / 'harness_fix_1201/tests/gazebo/contact_judge.py', r / 'tests/gazebo/contact_judge.py')),
                   ('judge_threshold', lambda r: (r / 'tests/gazebo/contact_judge.py').write_text((r / 'tests/gazebo/contact_judge.py').read_text().replace('MAX_GAP_S = 0.5 ', 'MAX_GAP_S = 5.0 '))),
                   ('aggregate_edit', lambda r: (r / 'aggregate.py').write_text((r / 'aggregate.py').read_text() + '#x\n'))):
    r = W / ('vh_' + name); shutil.copytree(H, r); edit(r); print(name, vh(r), '(기대 1)')
ast.parse((H / 'tests/gazebo/automap_driver.py').read_text()); print('driver 문법 OK')
print('## G. run 폴더 반례(상자 원점, 상자 놓은 시각 1000)')
def seg(t0, t1, xa, xb):
    n = int(round((t1 - t0) / 0.05))
    return [(t0 + i * 0.05, xa + (xb - xa) * i / n) for i in range(n)]
far, hit = -0.6, -0.29
def make(name, parts, events, boxes=(1,), requests=(1,)):
    run = W / 'synth/runs' / (name + '_x'); (run / 'ctl').mkdir(parents=True)
    (W / 'synth/console' / run.name).mkdir(parents=True); (W / 'synth/console' / run.name / 'pre.txt').write_text('plan=lowboxes explore_s=1\n')
    (run / 'gt.csv').write_text(''.join('%.4f,%.4f,0.0,0.0,0,0\n' % p for q in parts for p in q))
    (run / 'automap_gate_log.jsonl').write_text(''.join(json.dumps({'type': 'mapping', 'state': s, 'gate_t_wall': t}) + '\n' for s, t in events))
    if boxes is not None:
        (run / 'obstacle.json').write_text(json.dumps({'boxes': [{'n': n, 'xy': [0, 0], 't': 1000.0, 'size_m': 0.3, 'watch': []} for n in boxes]}))
    for n in requests: (run / 'ctl' / ('box.%d.request' % n)).write_text('0 0 0.3 0.08')
    return run
clean = [seg(1000, 1040, far, far)]
contact_late = [seg(1000, 1020, far, far), seg(1020, 1025, far, hit), seg(1025, 1030, hit, far), seg(1030, 1040, far, far)]
cases = [
 ('ok', 'CLEAR', make('ok', clean, [('RUNNING', 999), ('PAUSED', 1039)])),
 ('contact_after_watch', 'CONTACT', make('late', contact_late, [('RUNNING', 999), ('PAUSED', 1039)])),
 ('no_gate_log_end', 'DATA_INVALID', make('noend', contact_late, [('RUNNING', 999)])),
 ('mid_pause_then_crash(접촉은 중간 PAUSE 뒤, 마지막 PAUSE 없음)', 'CONTACT 또는 DATA_INVALID', make('midp', contact_late, [('RUNNING', 999), ('PAUSED', 1015), ('RUNNING', 1017)])),
]
for label, want, run in cases:
    rows, why = run_data.judge_run(run)
    got = [r['status'] for _, r, _ in rows]
    print(label, '| 기대', want, '| 결과', got, '' if all(g in want for g in got) and got else '<<')
r = make('lost', clean, [('RUNNING', 999), ('PAUSED', 1039)], boxes=(1,), requests=(1, 2))
rows, why = run_data.judge_run(r)
print('상자 요청 2개·기록 1개 | 기대 2번 상자를 자료 없음으로 | 결과 상자', [n for n, _, _ in rows], why, '<<' if len(rows) < 2 and not why else '')
p = subprocess.run([sys.executable, '-B', str(H / 'aggregate.py'), 'S=!ok,!late,!noend,!midp,!lost'], cwd=W / 'synth', capture_output=True, text=True)
print(p.stdout, p.stderr[-600:])
print('## I. G1·G2 변형')
def st(run):
    rows, why = run_data.judge_run(run); return [(n, r['status'], r.get('reason')) for n, r, _ in rows], why
def expect(label, run, want):
    got, why = st(run); g = [s for _, s, _ in got]
    print(label, '| 기대', want, '| 결과', got, why or '', '' if g == want else '<<')
P = [('RUNNING', 999), ('PAUSED', 1039)]
expect('G1 정지 요청만 남음', make('req', contact_late, [('RUNNING', 999), ('PAUSED', 1015), ('RUNNING', 1017), ('PAUSE_REQUESTED', 1039)]), ['DATA_INVALID'])
expect('G1 시작 STOPPED 뒤 RUNNING 중 끝', make('s0', contact_late, [('STOPPED', 998), ('RUNNING', 999)]), ['DATA_INVALID'])
expect('G1 마지막 STOPPED(정상)', make('stp', contact_late, [('RUNNING', 999), ('PAUSED', 1015), ('RUNNING', 1017), ('STOPPED', 1039)]), ['CONTACT'])
r = make('trunc', contact_late, P); (r / 'automap_gate_log.jsonl').open('a').write('{"type": "mapp')
expect('게이트 로그 끝 줄 파손', r, ['DATA_INVALID'])
r = make('g2done', clean, P, boxes=(1,), requests=(1, 2)); (r / 'ctl/box.2.done').write_text('data: true\n')
expect('G2 성공 회신·기록 없음', r, ['CLEAR', 'DATA_INVALID'])
r = make('g2empty', clean, P, boxes=(1,), requests=(1, 2)); (r / 'ctl/box.2.done').write_text('')
expect('G2 빈 회신', r, ['CLEAR', 'DATA_INVALID'])
r = make('g2false', clean, P, boxes=(1,), requests=(1, 2)); (r / 'ctl/box.2.done').write_text('data: false\n')
expect('G2 실패 회신은 제외', r, ['CLEAR'])
r = make('g2nojson', clean, P, boxes=None, requests=(1,))
expect('G2 obstacle.json 없음·요청 있음', r, ['DATA_INVALID'])
r = make('g2bad', clean, P, boxes=None, requests=(1,)); (r / 'obstacle.json').write_text('{"boxes": [')
expect('G2 obstacle.json 파손', r, ['DATA_INVALID'])
print('## J. 남는 경우(요구 밖; 기대는 이상적 판정)')
expect('게이트 로그가 중간 PAUSED 뒤로 유실, gt는 계속(접촉)', make('loglost', contact_late, [('RUNNING', 999), ('PAUSED', 1015)]), ['DATA_INVALID'])
r = make('g2timeout', clean, P, boxes=(1,), requests=(1, 2)); (r / 'ctl/box.2.done').write_text('Service call timed out\n')
expect('상자 생성 회신이 시간 초과 문구(생성 여부 불명)', r, ['CLEAR', 'DATA_INVALID'])
p = subprocess.run([sys.executable, '-B', str(H / 'aggregate.py'), 'T=!ok,!late,!noend,!midp,!lost,!g2nojson,!g2bad'], cwd=W / 'synth', capture_output=True, text=True)
print(p.stdout, p.stderr[-600:])
