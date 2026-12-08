"""Mock 바퀴 비영 출력 구간과 시험 판정 시각의 대조(읽기 전용). 장애 시험이 실제 이동 중이었는지, 이후 재개가 없는지 본다."""
import json
import sys
from pathlib import Path

for run in sys.argv[1:]:
    r = Path(run)
    nz = []
    total = 0
    for line in open(r / 'edge_out.csv'):
        t, v, w = map(float, line.strip().split(','))
        total += 1
        if abs(v) > 1e-4 or abs(w) > 1e-4:
            nz.append(t)
    bursts = []
    for t in nz:
        if bursts and t - bursts[-1][1] <= 1.0:
            bursts[-1][1] = t
            bursts[-1][2] += 1
        else:
            bursts.append([t, t, 1])
    # 판정·해제·요청 시각(드라이버 기록)
    marks = []
    for line in open(r / 'driver_topics.jsonl'):
        d = json.loads(line)
        if d.get('topic') == 'event':
            e = d['data']
            if e.get('type') in ('armed', 'disarmed'):
                marks.append((d['t'], e['type'] + ':' + str(e.get('code'))))
    for name in ('safety_reset.log', 'local_reset.log'):
        if (r / name).exists():
            marks += [(json.loads(x)['t'], 'OPERATOR_RESET ' + json.loads(x)['service']) for x in open(r / name) if x.startswith('{')]
    t0 = bursts[0][0] if bursts else 0
    print('=====', r.name, 'output rows', total, 'nonzero', len(nz), 'bursts', len(bursts))
    timeline = [(a, 'MOVE %.2f s (%d rows)' % (b - a, n)) for a, b, n in bursts] + marks
    for t, what in sorted(timeline):
        print('  %8.2f  %s' % (t - t0, what))
