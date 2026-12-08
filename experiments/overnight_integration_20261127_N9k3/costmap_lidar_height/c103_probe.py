#!/usr/bin/env python3
"""C103 재생 시험 관측자: ① 빈 Depth 점군(5 Hz, base_footprint)을 발행해 기억 노드의 Depth 건강 조건을 채우고(시험 전용),
② costmap 치명 셀 수 시계열, ③ global 의 경우 정적 지도(/map)에 없는 치명 셀 수, ④ 기억 노드 상태를 기록한다.
사용: c103_probe.py <출력 json> <관측 벽시계 초>"""
import json, sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String, Header
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

rclpy.init(); n = Node('c103_probe', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
tl = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
rows, mem, static = [], [], {}


def on_static(m):
    static.clear(); res = m.info.resolution; ox, oy = m.info.origin.position.x, m.info.origin.position.y
    d = np.array(m.data).reshape(m.info.height, m.info.width); ys, xs = np.nonzero(d >= 65)
    static['cells'] = {(int(round((ox + (x + .5) * res) / 0.05)), int(round((oy + (y + .5) * res) / 0.05))) for x, y in zip(xs, ys)}


def on_costmap(m):
    res = m.info.resolution; ox, oy = m.info.origin.position.x, m.info.origin.position.y
    d = np.array(m.data).reshape(m.info.height, m.info.width); ys, xs = np.nonzero(d >= 100)
    cells = {(int(round((ox + (x + .5) * res) / 0.05)), int(round((oy + (y + .5) * res) / 0.05))) for x, y in zip(xs, ys)}
    extra = None
    if static.get('cells') is not None:
        near = {(a + i, b + j) for a, b in static['cells'] for i in (-1, 0, 1) for j in (-1, 0, 1)}   # 1셀 정합 오차 허용
        extra = len(cells - near)
    rows.append({'t': n.get_clock().now().nanoseconds * 1e-9, 'lethal': len(cells), 'lethal_not_in_static': extra})


n.create_subscription(OccupancyGrid, '/map', on_static, tl)
n.create_subscription(OccupancyGrid, '/costmap/costmap', on_costmap, tl)
n.create_subscription(String, '/collision_monitor/memory_status', lambda m: mem.append(json.loads(m.data)), 10)
pub = n.create_publisher(PointCloud2, '/depth_obstacles/points', qos_profile_sensor_data)


def depth_tick():
    h = Header(); h.frame_id = 'base_footprint'; h.stamp = n.get_clock().now().to_msg()
    pub.publish(point_cloud2.create_cloud_xyz32(h, []))


import os
if not os.environ.get('REAL_DEPTH'):
    n.create_timer(0.2, depth_tick)
end = time.time() + float(sys.argv[2])
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.05)
states = {}
for s in mem:
    states[s.get('state')] = states.get(s.get('state'), 0) + 1
res = {'samples': len(rows), 'lethal_last': rows[-1]['lethal'] if rows else None, 'lethal_max': max([r['lethal'] for r in rows] or [0]),
       'not_in_static_last': rows[-1]['lethal_not_in_static'] if rows else None,
       'not_in_static_series': [r['lethal_not_in_static'] for r in rows][::10], 'lethal_series': [r['lethal'] for r in rows][::10],
       'memory_states': states, 'memory_reasons': sorted({str(s.get('reason'))[:120] for s in mem})[:8], 'memory_cells_last': (mem[-1].get('cells') if mem else None)}
json.dump(res, open(sys.argv[1], 'w'), indent=1)
print(json.dumps({k: v for k, v in res.items() if not k.endswith('series')}))
