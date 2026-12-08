#!/usr/bin/env python3
"""[Claude-05] 상자를 놓은 뒤 제어기·복구 로그의 시간 흐름(읽기만). 사용: python3 log_timeline.py runs/<id> <상자번호> [초]"""
import json
import re
import sys
from pathlib import Path

run, n, span = Path(sys.argv[1]), int(sys.argv[2]), float(sys.argv[3]) if len(sys.argv) > 3 else 40.0
t0 = next(b for b in json.load(open(run / 'obstacle.json'))['boxes'] if b['n'] == n)['t']
last = {}
for line in next(run.glob('central*automap.log')).read_text(errors='replace').splitlines():
    m = re.search(r'\[(\d{10}\.\d+)\] \[([^\]]+)\]: (.*)', line)
    if not m or not -1 <= float(m.group(1)) - t0 <= span:
        continue
    t, node, msg = float(m.group(1)) - t0, m.group(2), m.group(3)
    if re.search('collision ahead|Aborting handle|Running (spin|backup)|Collision Ahead|failed|completed|succeeded|new path|Begin navigating|Goal ', msg):
        if msg != last.get(node, ('', -9))[0] or t - last[node][1] > 2:
            print('%6.1f %-18s %s' % (t, node.split('.')[0], msg[:130]))
        last[node] = (msg, t)
