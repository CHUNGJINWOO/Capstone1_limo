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
