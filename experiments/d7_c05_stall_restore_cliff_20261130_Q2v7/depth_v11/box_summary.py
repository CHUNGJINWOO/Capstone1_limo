#!/usr/bin/env python3
"""[Claude-05] 상자를 만난 실행의 요약(읽기만): 접촉·간격·벗어남·정지 시간·충돌 판정 횟수. 사용: python3 box_summary.py runs/<id> [...]"""
import json
import math
import re
import sys
from pathlib import Path

for run in map(Path, sys.argv[1:]):
    if not (run / 'obstacle.json').is_file():
        print(run.name, 'NO_BOX')
        continue
    gt = [[float(v) for v in l.split(',')] for l in (run / 'gt.csv').read_text().split()]
    log = next(run.glob('central*automap.log'), None)
    text = log.read_text(errors='replace') if log else ''
    boxes = json.load(open(run / 'obstacle.json'))['boxes']
    for b in boxes:
        w = b['watch']
        sep = b.get('min_footprint_separation_m')
        # 상자를 놓은 뒤 관찰 시간 안에서 참값 이동이 5 cm 미만인 가장 긴 구간 [s]
        seg = [r for r in gt if b['t'] <= r[0] <= b['t'] + (w[-1]['t'] if w else 0)]
        still, j = 0.0, 0
        for i in range(len(seg)):
            while math.hypot(seg[i][1] - seg[j][1], seg[i][2] - seg[j][2]) > 0.05 or abs(seg[i][3] - seg[j][3]) > 1.0:
                j += 1
            still = max(still, seg[i][0] - seg[j][0])
        near = min((x['range'] for x in w), default=None)
        print(run.name[:30].ljust(30), 'box', b['n'], 'sep', None if sep is None else round(sep, 3),
              'closest_center', near, 'away_s', None if b.get('seconds_until_1m_away') is None else round(b['seconds_until_1m_away'], 1),
              'longest_no_translation_s', round(still, 1))
    print('   collision_ahead', len(re.findall('detected collision ahead', text)), 'clear_requests', len(re.findall('to clear entirely', text)),
          'spin_blocked', len(re.findall('Collision Ahead - Exiting Spin', text)), 'backup_blocked', len(re.findall('Collision Ahead - Exiting DriveOnHeading', text)))
