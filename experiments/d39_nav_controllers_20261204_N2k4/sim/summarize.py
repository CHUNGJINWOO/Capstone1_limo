#!/usr/bin/env python3
"""runs/*/result.json 을 표로. 무효(error) 실행도 따로 적는다(성능에는 넣지 않음). 사용: summarize.py [이름 접두어 ...]"""
import json
import sys
from pathlib import Path

R = Path(__file__).resolve().parents[1] / 'runs'
pick = sys.argv[1:] or ['']
rows, bad = [], []
for d in sorted(R.iterdir()):
    if not d.is_dir() or not any(d.name.startswith(p) for p in pick):
        continue
    f = d / 'result.json'
    if not f.exists():
        bad.append((d.name, 'result.json 없음'))
        continue
    r = json.loads(f.read_text())
    if r.get('error'):
        bad.append((d.name, r['error']))
        continue
    b, lg = r.get('box') or {}, r['log']
    ok = {4: '성공', 6: '중단', None: '시간초과'}.get(r.get('goal_status'), str(r.get('goal_status')))
    extra = ''
    if b:
        extra = 'box_gap=%s' % b.get('min_gap_m')
        if 'removed_at_s' in b:
            extra += ' moved=%s marked(g/l)=%s/%s cleared(g/l)=%s/%s' % (
                b.get('moved_0p15m_after_remove_s'), b['marked_before_remove']['global'], b['marked_before_remove']['local'],
                b.get('global_marks_cleared_after_s'), b.get('local_marks_cleared_after_s'))
    rows.append([d.name, r['scene'], r['nav2'].replace('nav2_nav_', '').replace('.yaml', ''), r['deadband'], ok, r['seconds'], r['end_pos_err_m'],
                 r['end_yaw_err_rad'], r['path_m'], r.get('xtrack_max_m'), r['min_gap_world_m'], r['commanded_but_no_motion_s'], r['weak_rotation_lt0p2_s'],
                 r['first_pure_rotation_nav_wz'], lg['progress_failures'], lg['plan_failures'], lg['spin'], lg['clear_costmap'], lg['monitor_stops'],
                 lg['escape_pass'], lg['collision_ahead'] + lg['no_valid_traj'], r.get('controller_cpu_percent'), len(r['latches']), extra])
head = ['실행', '장면', '설정', '불감대', '결과', 's', '위치오차', '방향오차', '이동m', '경로이탈max', '벽간격min', '명령있고정지s', '약한회전s', '첫회전wz',
        '진행실패', '계획실패', 'spin', 'costmap삭제', '정지영역', '회전탈출', '충돌/무궤적', 'ctrlCPU%', '래치', '장애물']
print('| ' + ' | '.join(head) + ' |')
print('|' + '---|' * len(head))
for x in rows:
    print('| ' + ' | '.join(str(v) for v in x) + ' |')
print('\n무효 실행 %d건' % len(bad))
for n, e in bad:
    print('-', n, e)
