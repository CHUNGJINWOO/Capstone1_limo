#!/usr/bin/env python3
"""[격리 namespace 전용] 재생 중 /map 마지막 것과 map→odom 변화를 기록한다. 사용: watch.py <결과.npz> (SIGINT 로 저장)"""
import math, signal, sys
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
from tf2_msgs.msg import TFMessage

stop = []
rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
signal.signal(signal.SIGINT, lambda *_: stop.append(1))
signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
n = Node('replay_watch'); last = {}; mo = []; ob = []
n.create_subscription(OccupancyGrid, '/map', lambda m: last.update(m=m), QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
def tf(m):
    for t in m.transforms:
        q = t.transform.rotation
        row = (t.header.stamp.sec + t.header.stamp.nanosec*1e-9, t.transform.translation.x, t.transform.translation.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
        if t.header.frame_id == 'map' and t.child_frame_id == 'odom': mo.append(row)
        elif t.header.frame_id == 'odom': ob.append(row)
n.create_subscription(TFMessage, '/tf', tf, 200)
while rclpy.ok() and not stop:
    rclpy.spin_once(n, timeout_sec=0.1)
m = last.get('m')
if m is None or not mo:
    print('FAIL 지도 또는 map→odom 미수신', m is not None, len(mo)); sys.exit(1)
np.savez_compressed(sys.argv[1], grid=np.array(m.data, np.int8).reshape(m.info.height, m.info.width), res=m.info.resolution,
                    origin=[m.info.origin.position.x, m.info.origin.position.y], mo=np.array(mo), ob=np.array(ob))
print('저장', sys.argv[1], 'map', m.info.width, m.info.height, 'map→odom', len(mo), 'odom', len(ob))
