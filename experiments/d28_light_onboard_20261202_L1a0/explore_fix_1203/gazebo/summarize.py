#!/usr/bin/env python3
"""q1·q2 결과 요약. 유효 = 오류 없음이고 시작 30 s 안의 안전 래치 없음(그 밖은 '무효'로 따로 센다. 지우지 않는다).
사용: summarize.py <runs 폴더>  → 표(마크다운)와 summary.json"""
import json
import pathlib
import re
import sys

root = pathlib.Path(sys.argv[1])
cells, invalid = {}, []
for d in sorted(root.glob('q[12]_*')):
    f = d / 'result.json'
    if not d.is_dir():
        continue
    if not f.exists():
        invalid.append((d.name, 'NO_RESULT'))
        continue
    r = json.loads(f.read_text())
    m = re.match(r'q\d_(floor|room)_db([\d.]+)_(base|A|B)_', d.name)
    early = [x for x in r.get('latches', []) if x.get('at_s', 0) < 30]
    if r.get('error') or early:
        invalid.append((d.name, r.get('error') or 'STARTUP_LATCH ' + ','.join(early[0]['reasons'])))
        continue
    cells.setdefault(m.groups(), []).append(dict(r, run=d.name))
K = [('completed', '완료'), ('explore_seconds', '시간 s'), ('map_area_m2', '면적 m²'), ('area_rate_m2_per_min', 'm²/분'), ('mean_speed', '평균 m/s'),
     ('still_ratio', '정지 비율'), ('rot', '회전 명령 성공/실패'), ('goal_changes_1m', '목표 변경(>1m)'), ('aba_returns_45s', 'A→B→A'),
     ('plan_failures', '계획 실패'), ('unreachable_repeats', '도달불가 반복'), ('progress_failures', '진행 실패'), ('spin', '복구 spin'), ('backup', 'backup'),
     ('contact_episodes', '접촉'), ('min_gap_m', '최소 간격 m'), ('monitor_stops', '감시 정지'), ('late', '30s 뒤 래치'), ('wasted_spin_windows', '헛회전 창')]
print('| 지도 | 마찰 가정 | 설정 | 실행 | ' + ' | '.join(n for _, n in K) + ' |')
print('|' + '---|' * (len(K) + 4))
for key in sorted(cells):
    for r in cells[key]:
        r['rot'] = '%s/%s' % (r.get('rotate_cmd_ok'), r.get('rotate_cmd_fail'))
        r['late'] = len(r.get('latches', []))
        print('| %s | %s | %s | %s | ' % (key + (r['run'][:2] + '_' + r['run'].split('_')[-1],)) + ' | '.join(str(r.get(k)) for k, _ in K) + ' |')
print('\n유효 %d, 무효 %d' % (sum(map(len, cells.values())), len(invalid)))
for n, why in invalid:
    print('- 무효', n, why[:90])
