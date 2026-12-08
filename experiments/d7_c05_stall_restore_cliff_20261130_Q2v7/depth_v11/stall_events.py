#!/usr/bin/env python3
"""[Claude-05] 긴 정지 구간의 사건 흐름(읽기만, sim): 게이트 승인·거부, 목표 결과(code), frontier 제외 목록, 제어기·계획기·복구 로그,
참값 위치·명령. 사용: python3 stall_events.py runs/<id> <시작초> <끝초>   (초는 맵핑 RUNNING 이후 첫 참값 표본 기준, stills.py와 같다)"""
import collections
import json
import math
import re
import sys
from pathlib import Path

run, a, b = Path(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])
gate = [json.loads(l) for l in (run / 'automap_gate_log.jsonl').read_text().splitlines()]
start = next(e['gate_t_wall'] for e in gate if e.get('type') == 'mapping' and e['state'] == 'RUNNING')
gt = [[float(v) for v in l.split(',')] for l in (run / 'gt.csv').read_text().split()]
t0 = next(g for g in gt if g[0] >= start)[0]
cmd = [[float(v) for v in l.split(',')] for l in (run / 'locked.csv').read_text().split()]
ev = []
for line in (run / 'driver_topics.jsonl').open():
    j = json.loads(line)
    if j['topic'] in ('result', 'event'):
        d = j['data']
        t = j['t'] - t0
        if a - 5 <= t <= b + 5:
            if 'outcome' in d:
                ev.append((t, 'RESULT  %s %s %s' % (d.get('request_id', '')[:22], d['outcome'], d.get('code', ''))))
            elif d.get('type') != 'authority':
                ev.append((t, 'EVENT   %s %s' % (d.get('type'), {k: v for k, v in d.items() if k in ('code', 'state', 'request_id', 'reason')})))
prev = None
for line in (run / 'frontiers.jsonl').read_text().splitlines():
    j = json.loads(line)
    t = j['t'] - t0
    if a - 5 <= t <= b + 5:
        key = (tuple(tuple(f['xy']) for f in j['frontiers'] if f['excluded']), len(j['frontiers']))
        if key != prev:
            ev.append((t, 'FRONTIER total %d excluded %d open %s' % (len(j['frontiers']), sum(f['excluded'] for f in j['frontiers']),
                       [tuple(f['xy']) for f in j['frontiers'] if not f['excluded']][:4])))
            prev = key
cnt, first = collections.Counter(), {}
for line in next(run.glob('central*automap.log')).read_text(errors='replace').splitlines():
    m = re.search(r'\[(\d{10}\.\d+)\] \[([^\]]+)\]: (.*)', line)
    if not m or not a <= float(m.group(1)) - t0 <= b:
        continue
    node, msg = m.group(2).split('.')[0], m.group(3)
    if node in ('depth_obstacle_filter',) or 'DEPTH' in msg:
        continue
    key = (node, re.sub(r'-?\d+\.\d+', '#', msg)[:120])
    cnt[key] += 1
    first.setdefault(key, (float(m.group(1)) - t0, msg[:150]))
    if re.search('Begin navigating|Goal canceled|Goal succeeded|Goal failed|failed to (create|generate)|Running (backup|wait|spin)|backup (failed|completed)|Exceeded time', msg):
        ev.append((float(m.group(1)) - t0, '%-8s %s' % (node[:8], msg[:140])))
for t, s in sorted(ev):
    print('%6.1f %s' % (t, s))
seg = [g for g in gt if t0 + a <= g[0] <= t0 + b]
moved = max(math.hypot(g[1] - seg[0][1], g[2] - seg[0][2]) for g in seg)
turned = max(abs(math.atan2(math.sin(g[3] - seg[0][3]), math.cos(g[3] - seg[0][3]))) for g in seg)
c = [r for r in cmd if t0 + a <= r[0] <= t0 + b]
print('--- gt start (%.2f, %.2f) max_move %.2f m max_turn %.2f rad | cmd samples %d nonzero_v %d nonzero_w %d' % (
    seg[0][1], seg[0][2], moved, turned, len(c), sum(abs(r[1]) > 0.005 for r in c), sum(abs(r[2]) > 0.02 for r in c)))
print('--- log message counts (node, message)')
for k, v in cnt.most_common(16):
    print('%5d %-18s %s' % (v, k[0][:18], k[1]))
