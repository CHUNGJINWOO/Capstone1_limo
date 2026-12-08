#!/usr/bin/env python3
"""[Claude-05 12-01] run의 벽·가구 접촉을 나눠 본다(읽기만, sim). 그 run의 월드를 쓴다.
① '명령(locked.csv)이 있는 0.5 s 창에서 명령의 40 % 미만만 움직임' 비율: 접촉(≤0.005 m) / 가까움(0.005~0.05 m) / 5 cm 밖.
② 접촉 표본에서 어느 높이 띠의 형상에 닿았는지(바퀴 아래 0.5~5 cm / 5~12.5 cm / LiDAR 높이 15~17 cm에도 형상이 있는지),
   물체별 접촉 시간. LiDAR 높이에 그 물체가 없으면 LiDAR로 볼 수 없는 부분이다.
사용: python3 -s -B contact_detail.py <run> [...]"""
import collections
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / 'tests/gazebo'))
import contact_judge as J  # noqa: E402
import world_geom as W  # noqa: E402
from geom2d import OUTLINES, distances  # noqa: E402

BANDS = {'low_0.5-5cm': (0.005, 0.05), 'mid_5-12.5cm': (0.05, 0.125), 'lidar_15-17cm': (0.15, 0.172)}


def analyse(run, worlds):
    gt, why = J.read_gt(run / 'gt.csv')
    origin = W.run_origin(run)
    if gt is None or origin is None or not (run / 'locked.csv').is_file():
        return {'run': run.name, 'status': 'DATA_INVALID', 'reason': why}
    world = worlds.for_run(run)[0]
    a = np.array([r[:4] for r in gt])[::5]
    locked = np.loadtxt(run / 'locked.csv', delimiter=',', ndmin=2)
    full = W.band_segments(world, origin, 0.005, 0.125)
    index = W.Index(full[0], 0.45)
    bands = {k: W.band_segments(world, origin, *v) for k, v in BANDS.items()}
    sep = np.full(len(a), 9.0)
    who = [''] * len(a)
    for i, (_, x, y, yaw) in enumerate(a):
        ids = index.near(x, y)
        if ids is not None:
            d = distances(full[0][ids], x, y, yaw, OUTLINES['sim'])
            k = int(d.argmin())
            sep[i], who[i] = float(d[k]), str(full[1][ids[k]])
    windows = {'contact': [0, 0], 'near': [0, 0], 'far': [0, 0]}
    for i in range(0, len(a), 5):
        t = a[i, 0]
        j = int(np.searchsorted(a[:, 0], t + 0.5))
        c = locked[(locked[:, 0] >= t) & (locked[:, 0] < t + 0.5)]
        if j >= len(a) or len(c) < 10:
            continue
        cmd, turn = np.abs(c[:, 1]).mean() * 0.5, np.abs(c[:, 2]).mean() * 0.5
        if not (cmd > 0.02 or turn > 0.05):
            continue
        key = 'contact' if sep[i] <= J.CONTACT_M else 'near' if sep[i] <= 0.05 else 'far'
        moved = math.hypot(a[j, 1] - a[i, 1], a[j, 2] - a[i, 2])
        rot = abs(math.atan2(math.sin(a[j, 3] - a[i, 3]), math.cos(a[j, 3] - a[i, 3])))
        windows[key][0] += 1
        windows[key][1] += bool((moved < 0.4 * cmd if cmd > 0.02 else True) and (rot < 0.4 * turn if turn > 0.05 else True))
    objects = collections.defaultdict(lambda: collections.Counter())
    for i in np.nonzero(sep <= J.CONTACT_M)[0]:
        name = who[i]
        objects[name]['seconds'] += 0.1
        _, x, y, yaw = a[i]
        for key, (segs, names) in bands.items():
            mine = segs[names == name]
            if len(mine) and distances(mine, x, y, yaw, OUTLINES['sim']).min() <= J.CONTACT_M:
                objects[name][key] += 0.1
    present = {n: bool((bands['lidar_15-17cm'][1] == n).any()) for n in objects}
    return {'run': run.name, 'commanded_not_moving': {k: '%d/%d' % (v[1], v[0]) for k, v in windows.items()},
            'contact_objects': {n: dict({k: round(v, 1) for k, v in c.items()}, has_lidar_height_part=present[n]) for n, c in objects.items()}}


if __name__ == '__main__':
    repo = next(p for p in HERE.parents if (p / 'capstone_ws').is_dir())
    worlds = W.Worlds(repo)
    for r in sys.argv[1:]:
        print(analyse(Path(r).resolve(), worlds), flush=True)
