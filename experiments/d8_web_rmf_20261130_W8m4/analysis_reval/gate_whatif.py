#!/usr/bin/env python3
"""[Claude-04] 가정 계산(시험 아님): shouldProcessScan의 이동 기준(minimum_travel_distance)을 바꾸면 odom 기록에서 처리 가능 횟수와
'마지막 처리 뒤 남는 odom 방향 오차'가 어떻게 달라지는지 센다. SLAM이 처리한 스캔에서 오차를 맞춘다는 것은 가정이다(기록 재생으로 확인 불가).
사용: python3 -B gate_whatif.py <reval_v85 폴더>"""
import bisect, json, math, sys
from pathlib import Path

ROOT = Path(sys.argv[1])
wrap = lambda a: math.atan2(math.sin(a), math.cos(a))
D = (0.2, 0.1, 0.05, 0.0)
print('run               save | ' + ' | '.join('d=%.2f n, 잔여 yaw(deg)' % d for d in D))
for run in sorted((ROOT / 'runs').iterdir()):
    bf = run / 'cli_save' / 'before.json'
    if not bf.is_file():
        continue
    load = lambda n: [[float(v) for v in x.split(',')][:4] for x in (run / n).read_text().split()]
    gt, od = load('gt.csv'), load('odom_lidar.csv')
    gk = [r[0] for r in gt]
    near = lambda t: gt[min(bisect.bisect_left(gk, t), len(gt) - 1)]
    t_end = max(json.loads(x)['t'] for x in (run / 'driver_topics.jsonl').read_text().splitlines() if '"gate"' in x)
    cells = []
    for d in D:
        last, n = od[0], 1
        for r in od[1:]:
            if r[0] > t_end:
                break
            if r[0] - last[0] >= 0.5 and (r[1] - last[1]) ** 2 + (r[2] - last[2]) ** 2 >= 0.8 * d * d:
                last, n = r, n + 1
        seg = [r for r in od if last[0] <= r[0] <= t_end]
        sg = [r for r in gt if last[0] <= r[0] <= t_end]
        err = sum(wrap(b[3] - a[3]) for a, b in zip(seg, seg[1:])) - sum(wrap(b[3] - a[3]) for a, b in zip(sg, sg[1:]))
        cells.append('%5d %7.1f' % (n, math.degrees(err)))
    s = json.loads(bf.read_text())['scores']
    print('%-17s %-4s | %s' % (run.name, 'WEAK' if s['hit_fraction'] < 0.6 else 'ok', ' | '.join(cells)))
