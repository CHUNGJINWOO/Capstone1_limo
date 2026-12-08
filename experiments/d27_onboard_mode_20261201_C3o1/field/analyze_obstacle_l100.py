#!/usr/bin/env python3
"""정지 상태 장애물 기록을 위에서 본 그림과 수치로 만든다(읽기 전용). 사용: analyze_obstacle.py <bag 폴더> <출력 접두사>

학습 메모: LiDAR 점, Depth 필터 점, local costmap의 치명(≥99) 칸을 모두 base_footprint(로봇 바닥 중심) 좌표로 옮겨 비교한다.
costmap은 odom 좌표라 마지막 odom→base_footprint 변환의 역을 쓴다(로봇은 정지). 참값(자 측정)이 없으면 '검출률'은 말할 수 없다.
"""
import json
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

bag, out = sys.argv[1], sys.argv[2]
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
tf, scans, clouds, maps = {}, [], [], []
while r.has_next():
    topic, data, _ = r.read_next()
    m = deserialize_message(data, types[topic])
    if topic in ('/tf', '/tf_static'):
        for t in m.transforms:
            q, p = t.transform.rotation, t.transform.translation
            x, y, z, w = q.x, q.y, q.z, q.w
            T = np.eye(4)
            T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                         [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                         [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
            T[:3, 3] = [p.x, p.y, p.z]
            tf[t.child_frame_id] = (t.header.frame_id, T)
    elif topic == '/scan':
        scans.append(m)
    elif topic == '/depth_obstacles/points':
        clouds.append(m)
    elif topic == '/local_costmap/costmap':
        maps.append(m)


def to_base(frame):
    """frame의 점을 base_footprint로 옮기는 4x4. odom이면 역변환."""
    if frame == 'base_footprint':
        return np.eye(4)
    if frame == 'odom':
        return np.linalg.inv(tf['base_footprint'][1])
    T = np.eye(4)
    while frame != 'base_footprint':
        parent, M = tf[frame]
        T, frame = M @ T, parent
    return T


def apply(T, pts):
    return (T[:3, :3] @ pts.T).T + T[:3, 3] if len(pts) else pts


S = []
for s in scans:
    a = s.angle_min + s.angle_increment * np.arange(len(s.ranges))
    rr = np.asarray(s.ranges)
    ok = np.isfinite(rr) & (rr > max(s.range_min, 0.05)) & (rr < s.range_max)
    S.append(apply(to_base(s.header.frame_id), np.c_[rr[ok] * np.cos(a[ok]), rr[ok] * np.sin(a[ok]), np.zeros(ok.sum())]))
D = []
for c in clouds:
    off = {f.name: f.offset for f in c.fields}
    n = c.width * c.height
    if not n:
        D.append(np.zeros((0, 3)))
        continue
    raw = np.frombuffer(bytes(c.data), np.uint8).reshape(n, c.point_step)
    p = np.stack([raw[:, off[k]:off[k] + 4].copy().view(np.float32)[:, 0] for k in 'xyz'], 1).astype(float)
    D.append(apply(to_base(c.header.frame_id), p[np.isfinite(p).all(1)]))
L = np.zeros((0, 3))
if maps:
    g = maps[-1]
    grid = np.asarray(g.data, np.int16).reshape(g.info.height, g.info.width)
    iy, ix = np.where(grid >= 100)
    pts = np.c_[g.info.origin.position.x + (ix + 0.5) * g.info.resolution, g.info.origin.position.y + (iy + 0.5) * g.info.resolution, np.zeros(len(ix))]
    L = apply(to_base(g.header.frame_id), pts)
S_all = np.vstack(S) if S else np.zeros((0, 3))
D_all = np.vstack(D) if D else np.zeros((0, 3))
roi = lambda p: p[(p[:, 0] > 0.15) & (p[:, 0] < 1.5) & (np.abs(p[:, 1]) < 0.8)] if len(p) else p
sf, df, lf = roi(S_all), roi(D_all), roi(L)


def covered(src, tgt, d=0.08):
    """src 점 가운데 d[m] 안에 tgt 점이 있는 비율."""
    if not len(src) or not len(tgt):
        return None
    sub = src[:: max(1, len(src) // 1500)]
    return round(float(np.mean([np.hypot(tgt[:, 0] - q[0], tgt[:, 1] - q[1]).min() <= d for q in sub])), 3)


low = df[df[:, 2] < 0.10] if len(df) else df
summary = {'scans': len(S), 'clouds': len(D), 'costmaps': len(maps), 'scan_frame': scans[0].header.frame_id if scans else None,
           'cloud_frame': clouds[0].header.frame_id if clouds else None,
           'laser_z': round(float(S_all[:, 2].mean()), 3) if len(S_all) else None,
           'front_scan_points': int(len(sf)), 'front_depth_points': int(len(df)),
           'depth_z_range': [round(float(df[:, 2].min()), 3), round(float(df[:, 2].max()), 3)] if len(df) else None,
           'front_lethal_cells': int(len(lf)),
           'scan_covered_by_lethal': covered(sf, lf), 'depth_covered_by_lethal': covered(df, lf),
           'low_depth_points_below_0.10': int(len(low)), 'low_depth_without_lidar_nearby': None if not len(low) or not len(sf) else round(1 - covered(low, sf), 3),
           'low_depth_covered_by_lethal': covered(low, lf),
           'nearest_scan_m': round(float(np.hypot(sf[:, 0], sf[:, 1]).min()), 3) if len(sf) else None,
           'nearest_depth_m': round(float(np.hypot(df[:, 0], df[:, 1]).min()), 3) if len(df) else None}
print(json.dumps(summary, ensure_ascii=False))
open(out + '.json', 'x').write(json.dumps(summary, ensure_ascii=False, indent=1))
fig, ax = plt.subplots(figsize=(7, 7))
if len(lf):
    ax.scatter(-lf[:, 1], lf[:, 0], s=60, marker='s', c='#bbbbbb', label='costmap lethal (>=99)')
if len(df):
    h = ax.scatter(-df[::3, 1], df[::3, 0], s=4, c=df[::3, 2], cmap='viridis', label='depth filter points (color=height m)')
    plt.colorbar(h, ax=ax, shrink=0.7)
if len(sf):
    ax.scatter(-sf[:, 1], sf[:, 0], s=3, c='red', label='LiDAR')
ax.plot([-0.11, 0.11, 0.11, -0.11, -0.11], [0.16, 0.16, -0.16, -0.16, 0.16], 'k-', label='robot (approx)')
ax.set_xlim(-0.8, 0.8)
ax.set_ylim(-0.2, 1.5)
ax.set_aspect('equal')
ax.set_xlabel('left <- y -> right [m]')
ax.set_ylabel('forward x [m]')
ax.legend(loc='lower right', fontsize=8)
ax.set_title('stationary obstacle view (base_footprint)')
fig.savefig(out + '.png', dpi=110)
