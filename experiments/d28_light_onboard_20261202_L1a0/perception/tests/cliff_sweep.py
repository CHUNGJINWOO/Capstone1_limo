#!/usr/bin/env python3
"""[Claude-05 12-02] 감시 구역 설정별: 합성 낙하의 **가장 먼 감지 거리**(가장자리가 이 값 이하인 모든 위치에서 DROP/UNKNOWN)와
실차 정상 바닥 기록의 OK 비율. 거리 = base_footprint에서 가장자리까지. 사용: python3 -s -B tests/cliff_sweep.py <바닥 bag>"""
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE)]
from cliff.core import CliffChecker, CliffSettings  # noqa: E402
from cliff_scenarios import Camera  # noqa: E402
from light_depth.core import depth_to_metres  # noqa: E402
from offline_compare import mount, read  # noqa: E402

info, tfs, frames = read(Path(sys.argv[1]))
tr, _ = mount(tfs)
cam = Camera(info.k, info.width, info.height, tr)
depths = [depth_to_metres(m.data, m.width, m.height, m.step, m.encoding, bool(m.is_bigendian)) for m in frames]
edges = [round(0.17 + 0.02 * i, 2) for i in range(50)]
scenes = {'open_drop': lambda e: dict(upper=lambda x, y: x < e),
          'ledge_10cm': lambda e: dict(upper=lambda x, y: x < e, lower=[(lambda x, y: x >= e, -0.10)]),
          'stairs': lambda e: dict(upper=lambda x, y: x < e,
                                   lower=[(lambda x, y, a=e + 0.28 * i: (x >= a) & (x < a + 0.28), -0.17 * (i + 1)) for i in range(8)])}
renders = {name: [cam.render(**make(e)) for e in edges] for name, make in scenes.items()}
out = {}
for label, kw in (('far0.80_x1', {}), ('far0.80_x2', {'x_cells': 2}), ('far0.90_x2', {'x_far': 0.90, 'x_cells': 2}),
                  ('far1.10_x4', {'x_far': 1.10, 'x_cells': 4})):
    c = CliffChecker(info.k, info.width, info.height, tr, CliffSettings(**kw))
    row = {}
    for name, imgs in renders.items():
        flags = [c.evaluate(d)['state'] != 'OK' for d in imgs]
        k = next((i for i, f in enumerate(flags) if not f), len(flags))
        row[name] = {'all_stop_up_to_m': edges[k - 1] if k else None}
    v = [c.evaluate(d)['state'] for d in depths]
    row['real_floor_ok_%'] = round(100 * v.count('OK') / len(v), 1)
    out[label] = row
print(json.dumps(out))
