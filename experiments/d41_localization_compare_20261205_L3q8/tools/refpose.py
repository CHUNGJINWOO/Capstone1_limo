#!/usr/bin/env python3
"""기록 당시 SLAM 이 낸 map->odom 과 odom->base_footprint 를 합성한 '기록 당시 자세'를 시점별로 낸다(참값 아님).
사용(ROS setup 셸): refpose.py <bag 폴더> <시작초> …"""
import json, math, sys
import rosbag2_py
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage

def yaw(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
def comp(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], math.atan2(math.sin(a[2] + b[2]), math.cos(a[2] + b[2])))
def inv(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-(c * a[0] + s * a[1]), -(-s * a[0] + c * a[1]), -a[2])

def poses(bag, times):
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    t0 = None; mo = ob = None; todo = sorted(times); out = {}
    while r.has_next() and todo:
        t, d, ts = r.read_next()
        t0 = t0 or ts
        if t == '/tf':
            for tr in deserialize_message(d, TFMessage).transforms:
                p = (tr.transform.translation.x, tr.transform.translation.y, yaw(tr.transform.rotation))
                if (tr.header.frame_id, tr.child_frame_id) == ('map', 'odom'): mo = p
                if (tr.header.frame_id, tr.child_frame_id) == ('odom', 'base_footprint'): ob = p
        if mo and ob and (ts - t0) * 1e-9 >= todo[0]:
            out[todo.pop(0)] = comp(mo, ob)
    return out

if __name__ == '__main__':
    for k, v in poses(sys.argv[1], [float(x) for x in sys.argv[2:]]).items():
        print(json.dumps(dict(t=k, x=round(v[0], 3), y=round(v[1], 3), yaw=round(v[2], 3))))
