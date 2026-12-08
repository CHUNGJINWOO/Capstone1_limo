#!/usr/bin/env python3
"""[격리 namespace 전용] 재생 중 /map_carto(확률)·/map(3값) 마지막 것과 map->odom·odom TF 를 기록한다.
사용: watch.py <결과.npz> (SIGINT 로 저장). d36 mapdrift/watch.py 를 바탕으로 /map_carto 와 발행자 수 기록을 더했다."""
import math
import signal
import sys
import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_msgs.msg import TFMessage

stop = []
rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
signal.signal(signal.SIGINT, lambda *_: stop.append(1))
signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
n = Node('replay_watch')
last, count, mo, ob = {}, {'/map_carto': 0, '/map': 0}, [], []
latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
for topic in count:
    def on_map(m, topic=topic):
        last[topic] = m
        count[topic] += 1
    n.create_subscription(OccupancyGrid, topic, on_map, latched)


def tf(m):
    for t in m.transforms:
        q, p = t.transform.rotation, t.transform.translation
        row = (t.header.stamp.sec + t.header.stamp.nanosec * 1e-9, p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        if t.header.frame_id == 'map' and t.child_frame_id == 'odom':
            mo.append(row)
        elif t.header.frame_id == 'odom' and t.child_frame_id == 'base_footprint':
            ob.append(row)


n.create_subscription(TFMessage, '/tf', tf, 500)
while rclpy.ok() and not stop:
    rclpy.spin_once(n, timeout_sec=0.1)
raw, tri = last.get('/map_carto'), last.get('/map')
if raw is None or tri is None or not mo or not ob:
    print('FAIL 미수신 map_carto=%s map=%s map->odom=%d odom=%d' % (raw is not None, tri is not None, len(mo), len(ob)))
    sys.exit(1)
g = np.array(tri.data, np.int8).reshape(tri.info.height, tri.info.width)
raw_g = np.array(raw.data, np.int8).reshape(raw.info.height, raw.info.width)
np.savez_compressed(sys.argv[1], grid=g, raw=raw_g, res=raw.info.resolution,
                    origin=[raw.info.origin.position.x, raw.info.origin.position.y], mo=np.array(mo), ob=np.array(ob))
occ = int((g == 100).sum())
print('저장', sys.argv[1], 'map', g.shape[1], g.shape[0], 'occupied', occ, 'free', int((g == 0).sum()), '지도 수신', count, 'map->odom', len(mo), 'odom', len(ob))
sys.exit(0 if occ > 200 else 1)          # 빈 지도는 실패
