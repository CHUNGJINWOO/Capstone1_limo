#!/usr/bin/env python3
"""[Claude-05 12-01] 지난 PASS 가운데 3차 판정과 어긋나는 것을 **정정 이력**으로 적는다(읽기만; 원래 결과 파일은 바꾸지 않는다).
입력: results_<날짜>/recheck.json·map_eval.json 과 각 run의 result_automap.json. 사용(Q2v7에서):
python3 -s -B harness_fix3_1201/corrections.py harness_fix3_1201/results_1201b <새 출력.md>"""
import hashlib
import json
import sys
from pathlib import Path

results, target = Path(sys.argv[1]), Path(sys.argv[2])
if target.exists():
    sys.exit('덮어쓰지 않는다: %s' % target)
walls = {r['run']: r for r in json.loads((results / 'recheck.json').read_text())['runs']}
maps = {r['run']: r for r in json.loads((results / 'map_eval.json').read_text())['results']}
MOTION_CHECKS = ('driven_path_clear_of_mapped_obstacles', 'obstacle_not_touched', 'obstacle_footprint_clear', 'boxes_footprint_clear_whole_run')
lines = ['# 지난 PASS의 정정 이력 (Claude-05, 12-01, sim)', '',
         '원래 결과 파일은 지우거나 고치지 않았다. 아래 항목은 **원래의 PASS를 그 뜻으로 인용하면 안 된다**는 기록이다.',
         '입력: `%s/recheck.json` sha256 %s, `map_eval.json` sha256 %s' % (results.name,
             hashlib.sha256((results / 'recheck.json').read_bytes()).hexdigest()[:16],
             hashlib.sha256((results / 'map_eval.json').read_bytes()).hexdigest()[:16]), '',
         '## 1. 이동·접촉 PASS가 있었지만 벽·가구에 닿은 run (모의 외형, 투영 계산)',
         '원래 점검은 놓은 상자 또는 **저장 지도에 찍힌** 점유 칸과의 거리만 보았다. 지도에 없는 가구 부피는 볼 수 없었다.', '',
         '| run | 원래 PASS였던 이동·접촉 점검 | 닿은 물체(5 mm 이하) |', '|---|---|---|']
count = 0
for run, r in sorted(walls.items()):
    w = r['walls']['sim']
    if w['status'] != 'CONTACT':
        continue
    f = Path(run) / 'result_automap.json'
    passed = []
    if f.is_file():
        passed = [c['name'] for c in json.loads(f.read_text()).get('checks', []) if c.get('name') in MOTION_CHECKS and c.get('status') == 'PASS']
    count += 1
    lines.append('| %s | %s | %s |' % (run, ', '.join(passed) or '(해당 PASS 없음 또는 결과 파일 없음)',
                                       ', '.join(sorted(k for k, v in w['near_below_5cm'].items() if v <= 0.005))))
lines += ['', '%d run.' % count, '', '## 2. 저장 점검 PASS(SAVE_OK)였지만 저장 시점 위치·방향이 참값과 어긋난 run',
          '기준은 감사 보고서가 **제안**한 0.25 m·3°(승인된 기준 아님). `SAVE_OK`는 지도와 방금 스캔의 자기 일치만 뜻한다.', '',
          '| run | 위치 오차 [m] | 방향 오차 [°] | hit | 같은 측정의 절대 판정 | 벽 겹침(절대) |', '|---|---|---|---|---|---|']
rows = []
for run, r in maps.items():
    s = r.get('save') or {}
    if s.get('cli') != 'SAVE_OK' or s.get('truth_verdict') != 'EXCEEDS':
        continue
    full = next((k for k in walls if k.split('/')[0] + '/' + k.split('/')[-1] == run), run)
    wall = ((r.get('map') or {}).get('absolute') or {}).get('on_wall_fraction')
    rows.append((s['pos_err_m'], '| %s | %.3f | %.2f | %.2f | %s | %s |' % (full, s['pos_err_m'], s['yaw_err_deg'], s['cli_hit'],
                 'pass' if s.get('abs_pass') else s.get('abs_alignment'), wall)))
lines += [row for _, row in sorted(rows, reverse=True)]
big = sum(1 for p, _ in rows if p > 0.25)
lines += ['', '%d run (위치 0.25 m 초과 %d, 방향만 3° 이상 %d).' % (len(rows), big, len(rows) - big), '',
          '## 3. 상자 접촉', '2차 재계산(`../harness_fix2_1201/CONTACT_RECHECK_V3_table.md`)과 전체 상태가 달라진 상자는 없다(접촉 7).',
          '', '## 4. 기록이 불완전한 run', '누락 목록은 `%s/RECHECK_V3.md`의 \'기록 누락\' 절. 불완전한 run의 정지·탐색 지표는 그 스트림을 쓰는 한 확정값이 아니다.' % results.name]
target.write_text('\n'.join(lines) + '\n')
print(count, len(rows), big)
