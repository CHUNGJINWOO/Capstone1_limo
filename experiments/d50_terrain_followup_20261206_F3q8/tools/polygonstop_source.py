#!/usr/bin/env python3
"""[d50] 12-05 18:41 PolygonStop 발동 때 정지 구역 안의 점이 어느 입력(LiDAR /scan, 깊이 원본 점군)에서 왔는지 기록에서 센다.

학습 메모: collision_monitor 는 두 입력의 점을 합쳐 구역 안이 max_points(3) 를 넘으면 정지한다. 여기서는 같은 구역
(x 0~0.4, |y|≤0.18)과 같은 높이 창(깊이 0.025~0.35)을 적용한다. LiDAR 는 laser x=0.103(회전 탈출 노드의 모델값), yaw 0 가정.
collision_monitor 내부 계산의 재현이 아니라 입력 점의 사후 집계다.
"""
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs_py import point_cloud2

T0, T1 = 1796463655.0, 1796463672.0
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id=sys.argv[2] if len(sys.argv) > 2 else 'sqlite3'),
            rosbag2_py.ConverterOptions('cdr', 'cdr'))
types = {t.name: t.type for t in reader.get_all_topics_and_types()}
want = ['/scan', '/depth_obstacles/points', '/cmd_vel_smoothed', '/cmd_vel_cm', '/cmd_vel_checked']
reader.set_filter(rosbag2_py.StorageFilter(topics=want))
reader.seek(int(T0 * 1e9))
rows, cmd = [], {}
while reader.has_next():
    topic, raw, ns = reader.read_next()
    t = ns * 1e-9
    if t > T1:
        break
    m = deserialize_message(raw, get_message(types[topic]))
    if topic == '/scan':
        r = np.asarray(m.ranges, float)
        a = m.angle_min + m.angle_increment * np.arange(r.size)
        ok = np.isfinite(r) & (r >= m.range_min) & (r <= m.range_max) & (r > 0)
        x, y = 0.103 + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
        inside = (x >= 0) & (x <= 0.4) & (np.abs(y) <= 0.18)
        info = (round(float(np.median(x[inside])), 3), round(float(np.median(y[inside])), 3)) if inside.any() else None
        rows.append((t, 'scan', int(inside.sum()), info))
    elif topic == '/depth_obstacles/points':
        p = np.array([[q[0], q[1], q[2]] for q in point_cloud2.read_points(m, field_names=('x', 'y', 'z'), skip_nans=True)], float).reshape(-1, 3)
        inside = (p[:, 0] >= 0) & (p[:, 0] <= 0.4) & (np.abs(p[:, 1]) <= 0.18) & (p[:, 2] >= 0.025) & (p[:, 2] <= 0.35)
        info = (round(float(p[inside, 0].min()), 3), round(float(p[inside, 2].min()), 3), round(float(p[inside, 2].max()), 3)) if inside.any() else None
        rows.append((t, 'depth', int(inside.sum()), info))
        if len(p):
            rows.append((t, 'depth_any', int(len(p)), (round(float(p[:, 0].min()), 3),)))
    else:
        cmd.setdefault(topic, []).append((t, m.linear.x, m.angular.z))
# 발동 구간: smoothed 는 0 이 아닌데 cm 출력이 0
smoothed = np.array(cmd.get('/cmd_vel_smoothed', []))
stops = []
for t, vx, wz in cmd.get('/cmd_vel_cm', []):
    i = np.searchsorted(smoothed[:, 0], t) - 1
    blocked = i >= 0 and (abs(smoothed[i, 1]) > 0.01 or abs(smoothed[i, 2]) > 0.05) and abs(vx) < 1e-6 and abs(wz) < 1e-6
    stops.append((t, blocked, float(smoothed[i, 1]) if i >= 0 else 0.0, float(smoothed[i, 2]) if i >= 0 else 0.0))
runs, cur = [], None
for t, blocked, vx, wz in stops:
    if blocked:
        cur = [t, t, vx, wz] if cur is None else [cur[0], t, cur[2], cur[3]]
    elif cur is not None:
        runs.append(cur)
        cur = None
if cur:
    runs.append(cur)
print('cm 0 출력(입력은 비0) 구간:', len(runs))
for a, b, vx, wz in runs:
    sel = [r for r in rows if a - 0.3 <= r[0] <= a + 0.15]
    s = [r for r in sel if r[1] == 'scan']
    d = [r for r in sel if r[1] == 'depth']
    print(f'\n{a:.2f} ~ {b:.2f} ({b - a:.2f}s) smoothed vx={vx:.2f} wz={wz:.2f}')
    print('  scan 구역 안 점수(프레임별):', [r[2] for r in s], ' 대표 위치(x,y):', next((r[3] for r in reversed(s) if r[2] > 3), None))
    print('  depth 구역 안 점수(프레임별):', [r[2] for r in d], ' (x최소, z최소, z최대):', next((r[3] for r in reversed(d) if r[2]), None))
alld = [r for r in rows if r[1] == 'depth']
anyd = [r[3][0] for r in rows if r[1] == 'depth_any']
print('\n전체 창', T1 - T0, 's: depth 프레임', len(alld), '구역 안 점>3 프레임', sum(r[2] > 3 for r in alld),
      '| scan 프레임', sum(r[1] == 'scan' for r in rows), '구역 안 점>3 프레임', sum(r[1] == 'scan' and r[2] > 3 for r in rows),
      '| depth 점의 최소 x', min(anyd) if anyd else None)
