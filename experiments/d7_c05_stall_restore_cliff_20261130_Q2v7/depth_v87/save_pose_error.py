#!/usr/bin/env python3
"""[Claude-05] CLI SAVE 직전 위치추정 오차(읽기만, sim): cli_save/before.json의 pose(map) 대 파일 시각의 참값. 맵핑 중 map 위치 오차의
최대(driver_topics의 gate localization pose 대 참값)도 낸다. 사용: python3 -B save_pose_error.py runs/<id> [...]"""
import json
import math
import sys
from pathlib import Path

import numpy as np

for run in map(Path, sys.argv[1:]):
    try:
        gt = np.array([[float(v) for v in l.split(',')] for l in (run / 'gt.csv').read_text().split()])[:, :4]
        f = run / 'cli_save/before.json'
        b = json.loads(f.read_text())
        pose = b['tf_pose']                                   # [x, y, yaw(도)]
        when = f.stat().st_mtime
    except (OSError, ValueError, KeyError) as e:
        print(run.name, 'NO_DATA', e)
        continue
    g = gt[min(np.searchsorted(gt[:, 0], when), len(gt) - 1)]
    yaw = math.radians(pose[2])
    dp = math.hypot(pose[0] - g[1], pose[1] - g[2])
    dy = math.degrees(abs(math.atan2(math.sin(yaw - g[3]), math.cos(yaw - g[3]))))
    worst = 0.0
    for line in (run / 'driver_topics.jsonl').open():
        j = json.loads(line)
        if j['topic'] == 'gate':
            p = (j['data'].get('localization') or {}).get('pose')
            if p and gt[0, 0] <= j['t'] <= when:
                q = gt[min(np.searchsorted(gt[:, 0], j['t']), len(gt) - 1)]
                worst = max(worst, math.hypot(p[0] - q[1], p[1] - q[2]))
    print('%-34s save_pose_err %.2f m %.1f deg | worst_map_pos_err_during_run %.2f m' % (run.name[:34], dp, dy, worst))
