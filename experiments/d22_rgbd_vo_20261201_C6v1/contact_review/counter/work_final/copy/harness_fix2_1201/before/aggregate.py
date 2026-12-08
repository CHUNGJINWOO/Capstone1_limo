#!/usr/bin/env python3
"""[Claude-05] 설정별 합계(읽기만, sim): 상자 만남(관찰 중 중심 거리 0.8 m 미만)·접촉(외곽 간격 0)·최소 간격·관찰 시간 안 벗어남,
주행 구간(맵핑 RUNNING~PAUSE) 대비 15 s 이상 정지 합. 사용: python3 aggregate.py 이름=run접두,접두,... [...]  (정지 합에서 관찰 45 s 짜리 짧은 상자 시험은 '!'를 붙여 뺀다)"""
import json
import subprocess
import sys
import re
from pathlib import Path

for arg in sys.argv[1:]:
    name, prefixes = arg.split('=')
    enc = hit = away = runs = 0
    seps, still, drive = [], 0, 0
    for p in prefixes.split(','):
        skip = p.startswith('!')
        found = sorted(Path('runs').glob(p.lstrip('!') + '_*'))
        assert len(found) == 1, (p, found)
        run = found[0]
        runs += 1
        if (run / 'obstacle.json').is_file():
            for b in json.load(open(run / 'obstacle.json'))['boxes']:
                if min((w['range'] for w in b['watch']), default=9) >= 0.8:
                    continue
                enc += 1
                s = b['min_footprint_separation_m']
                seps.append(s)
                hit += s <= 0.005
                away += b['seconds_until_1m_away'] is not None
        if not skip:
            out = subprocess.run([sys.executable, '-B', 'stills.py', str(run)], capture_output=True, text=True, check=True).stdout
            m = re.search(r'drive_span_s (\d+) .*total_s (\d+)', out)
            drive, still = drive + int(m.group(1)), still + int(m.group(2))
    print('%-22s runs %2d | box %2d contact %d min_sep %s away %d/%d | still %d / %d s = %s' % (
        name, runs, enc, hit, None if not seps else round(min(seps), 3), away, enc, still, drive, '-' if not drive else '%d%%' % round(100 * still / drive)))
