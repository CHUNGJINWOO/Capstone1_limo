#!/usr/bin/env python3
"""[Claude-05 12-01] slam_toolbox 2.6.10의 스캔 통과 조건을 기록된 odom에 다시 적용한다(오프라인 모사, 설치 바이너리 실행 아님).

[대상 코드] humble dccc5d1 `SlamToolbox::shouldProcessScan`: 직전 통과 뒤 minimum_time_interval(0.5 s) 경과 **그리고**
  위치 이동² ≥ 0.8 × minimum_travel_distance²(0.2 m → 0.179 m). 방향 변화는 보지 않는다. 처음 4개 스캔 제한(scan_ctr < 5) 포함.
[비교 조건] '위치 또는 방향(≥0.2 rad)' — upstream(issue #807, commit 649a50e)이 선택 항목으로 넣은 방향 검사를 **근사**한 것이며
  upstream 코드를 그대로 옮긴 것은 아니다. 뒤 단계 Karto HasMovedEnough는 시간(0.5 s)만 지나도 통과하므로 따로 거르지 않는다.
[입력] odom_lidar.csv(t, x, y, yaw) — 스캔 주기(10 Hz)마다 한 줄이라 스캔 시각의 대용으로 쓴다. 맵핑 RUNNING~PAUSE 구간만.
[출력] 통과 스캔 수, 통과 스캔 사이의 최대 방향 변화(참값 gt 기준), 45° 넘게 돌 동안 통과 0인 구간 수.
사용: python3 -s -B gate_replay.py <run 폴더> [...]"""
import json
import math
import sys
from pathlib import Path

import numpy as np

MIN_T, MIN_D, MIN_H = 0.5, 0.2, 0.2


def load(path):
    rows = []
    for l in path.read_text().split('\n')[:-1]:
        rows.append([float(v) for v in l.split(',')[:4]])
    return np.array(rows)


def accept(odom, use_heading):
    out, last = [0], 0
    for i in range(1, len(odom)):
        t, x, y, a = odom[i]
        if i + 1 < 5 or t - odom[last, 0] < MIN_T:
            continue
        moved = (x - odom[last, 1]) ** 2 + (y - odom[last, 2]) ** 2 >= 0.8 * MIN_D ** 2
        turned = abs(math.atan2(math.sin(a - odom[last, 3]), math.cos(a - odom[last, 3]))) >= MIN_H
        if moved or (use_heading and turned):
            out.append(i)
            last = i
    return out


def summary(odom, gt, picked):
    yaw = np.unwrap(gt[:, 3])
    edges = [odom[i, 0] for i in picked] + [odom[-1, 0]]
    worst, blind = 0.0, 0
    for a, b in zip(edges, edges[1:]):
        part = yaw[(gt[:, 0] >= a) & (gt[:, 0] <= b)]
        if len(part) < 2:
            continue
        span = float(part.max() - part.min())
        worst = max(worst, span)
        blind += span > math.radians(45)
    return {'scans': len(picked), 'max_turn_between_deg': round(math.degrees(worst), 1), 'gaps_over_45deg': int(blind)}


def window(run):
    ev = [json.loads(l) for l in (run / 'automap_gate_log.jsonl').read_text().splitlines()]
    states = [(e.get('state'), e.get('gate_t_wall')) for e in ev if e.get('type') == 'mapping']
    start = next(t for s, t in states if s == 'RUNNING')
    end = [t for s, t in states if s in ('PAUSED', 'STOPPED')][-1]
    return start, end


totals = {k: [0, 0, 0] for k in ('2.6.10', 'with_heading')}
n = skipped = 0
for run in map(Path, sys.argv[1:]):
    try:
        t0, t1 = window(run)
        odom, gt = load(run / 'odom_lidar.csv'), load(run / 'gt.csv')
        odom = odom[(odom[:, 0] >= t0) & (odom[:, 0] <= t1)]
        assert len(odom) > 20
    except (OSError, ValueError, StopIteration, IndexError, AssertionError) as e:
        skipped += 1
        print(run, 'NO_DATA', type(e).__name__)
        continue
    n += 1
    line = []
    for name, flag in (('2.6.10', False), ('with_heading', True)):
        s = summary(odom, gt, accept(odom, flag))
        totals[name][0] += s['scans']
        totals[name][1] = max(totals[name][1], s['max_turn_between_deg'])
        totals[name][2] += s['gaps_over_45deg']
        line.append('%s scans %d max_turn %.1f over45 %d' % (name, s['scans'], s['max_turn_between_deg'], s['gaps_over_45deg']))
    print(run, ' | '.join(line))
print('TOTAL runs %d (no data %d):' % (n, skipped), '; '.join('%s scans %d, max turn without a processed scan %.1f deg, gaps>45deg %d' % (k, *v) for k, v in totals.items()))
