#!/usr/bin/env python3
"""[d50] 정지 구역(x≤0.4 m) 안에서 깊이 카메라가 볼 수 있는 가장 낮은 높이(기록의 TF·내부 파라미터로 계산).

학습 메모: 화면 맨 아랫줄 광선보다 아래에 있는 것은 그 거리에서 화면에 들어오지 않는다. 같은 TF 를 쓰는 깊이 장애물 노드도
그 아래의 점을 만들 수 없다. 장착 자세 실측과 실물 상자 시험은 하지 않았다(기하 계산).
"""
import json
import sys

import numpy as np

import ground_state as G

out = {}
for name in ('west2', 'manual9', 'manual4'):
    r = G.load(name)
    ray = r.cam_R @ np.array([(320 - 330.6) / r.fy, (399 - r.cy) / r.fy, 1.0])
    o = r.cam_t
    slope = -ray[2] / ray[0]                                   # 앞으로 1 m 갈 때 내려가는 높이
    floor_x = o[0] + o[2] / slope
    out[name] = {'bottom_ray_down_deg': round(float(np.degrees(np.arctan(slope))), 2), 'nearest_floor_x_m': round(float(floor_x), 3),
                 'min_visible_height_mm': {str(x): round(float(max(0.0, o[2] - slope * (x - o[0]))) * 1000, 1) for x in (0.2, 0.3, 0.4, 0.45, 0.5, 0.55)},
                 'x_where_object_leaves_view_m': {f'{h}mm': round(float(o[0] + (o[2] - h / 1000) / slope), 3) for h in (25, 30, 50, 80, 100)}}
text = json.dumps(out, indent=1, ensure_ascii=False)
if len(sys.argv) > 1:
    with open(sys.argv[1], 'x') as f:
        f.write(text)
print(text)
