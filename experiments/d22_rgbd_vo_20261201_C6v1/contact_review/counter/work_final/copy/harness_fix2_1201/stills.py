#!/usr/bin/env python3
"""[Claude-05] 맵핑 중 참값 기준 정지 구간(5 cm·1 rad 안)이 15 s 이상인 곳(읽기만, sim). 명령이 있었던 구간만 세지 않고 모두 센다.
구간은 게이트의 맵핑 RUNNING부터 PAUSE 요청까지다. 사용: python3 stills.py runs/<id> [...]"""
import json
import math
import sys
from pathlib import Path

for run in map(Path, sys.argv[1:]):
    rows = lambda n: [[float(v) for v in l.split(',')] for l in (run / (n + '.csv')).read_text().split()]
    gt = rows('gt')
    states = {}
    for line in (run / 'automap_gate_log.jsonl').read_text().splitlines():
        e = json.loads(line)
        if e.get('type') == 'mapping':
            states.setdefault(e['state'], e['gate_t_wall'])
    if 'RUNNING' not in states:
        print(run.name, 'NOT_RUNNING')
        continue
    seg = [r for r in gt if states['RUNNING'] <= r[0] <= states.get('PAUSE_REQUESTED', gt[-1][0])]
    spans, j = [], 0
    for i in range(1, len(seg)):
        if math.hypot(seg[i][1] - seg[j][1], seg[i][2] - seg[j][2]) > 0.05 or abs(math.atan2(math.sin(seg[i][3] - seg[j][3]), math.cos(seg[i][3] - seg[j][3]))) > 1.0:
            if seg[i - 1][0] - seg[j][0] >= 15:
                spans.append((round(seg[j][0] - seg[0][0]), round(seg[i - 1][0] - seg[j][0]), round(seg[j][1], 1), round(seg[j][2], 1)))
            j = i
    if seg and seg[-1][0] - seg[j][0] >= 15:
        spans.append((round(seg[j][0] - seg[0][0]), round(seg[-1][0] - seg[j][0]), round(seg[j][1], 1), round(seg[j][2], 1)))
    print(run.name[:34].ljust(34), 'drive_span_s', round(seg[-1][0] - seg[0][0]), 'stills>=15s (start,dur,x,y)', spans, 'total_s', sum(s[1] for s in spans))
