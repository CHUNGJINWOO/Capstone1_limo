#!/usr/bin/env python3
"""[Claude-05] 실행별 주행 지표(읽기만): 목표 결과, 제어기 포기·진행 실패·복구 거부, 참값 이동. 사용: python3 nav_metrics.py runs/<id> [...]
좁은 곳에서 '더 일찍 멈춤'의 부작용을 비교하려는 것이므로, 상자 시험과 상자 없는 긴 탐색을 같은 지표로 센다."""
import math
import re
import sys
from pathlib import Path

PATTERNS = {'collision_msgs': 'detected collision ahead', 'progress_fail': 'Failed to make progress',
            'follow_abort': r'\[follow_path\] \[ActionServer\] Aborting handle', 'spin_run': 'Running spin',
            'spin_blocked': 'Collision Ahead - Exiting Spin', 'backup_run': 'Running backup',
            'backup_blocked': 'Collision Ahead - Exiting DriveOnHeading', 'plan_fail': 'failed to create plan|failed to generate a valid path',
            'goal_fail': r'bt_navigator.*Goal failed', 'goal_ok': r'bt_navigator.*Goal succeeded', 'clear_requests': 'to clear entirely'}

for run in map(Path, sys.argv[1:]):
    log = next(run.glob('central*automap.log'), None)
    if log is None:
        print(run.name, 'NO_LOG')
        continue
    text = log.read_text(errors='replace')
    counts = {k: len(re.findall(v, text)) for k, v in PATTERNS.items()}
    dist = span = None
    if (run / 'gt.csv').is_file():
        gt = [[float(v) for v in l.split(',')] for l in (run / 'gt.csv').read_text().split()]
        # 표본 사이 잡음이 쌓이지 않게 2 cm 이상 움직였을 때만 더한다.
        dist, last = 0.0, gt[0]
        for r in gt[1:]:
            d = math.hypot(r[1] - last[1], r[2] - last[2])
            if d >= 0.02:
                dist, last = dist + d, r
        span = gt[-1][0] - gt[0][0]
    summ = ''
    for f in run.glob('driver*automap.log'):
        m = re.search(r"frontier_goals_succeeded.*", f.read_text(errors='replace'))
        summ = m.group(0)[:220] if m else summ
    print(run.name, 'gt_m', None if dist is None else round(dist, 1), 'span_s', None if span is None else round(span))
    print('  ', counts)
    print('  ', summ)
