#!/usr/bin/env python3
"""Cache /scan_slam (ranges, angles, stamps) and the static base_footprint->laser transform from a rosbag2 into an .npz. Needs ROS 2 env. usage: extract_scans.py BAG OUT.npz"""
import math, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
ty = {t.name: t.type for t in r.get_all_topics_and_types()}
sc, st, tfm = get_message(ty['/scan_slam']), get_message(ty['/tf_static']), get_message(ty['/tf'])
T, R, static = [], [], {}
meta = None
while r.has_next():
    tp, d, _ = r.read_next()
    if tp == '/scan_slam':
        m = deserialize_message(d, sc)
        T.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9); R.append(np.array(m.ranges, dtype=np.float32))
        meta = (m.angle_min, m.angle_increment, m.range_min, m.range_max, m.header.frame_id)
    elif tp == '/tf':
        for t in deserialize_message(d, tfm).transforms:
            if t.child_frame_id == 'laser_link' and (t.header.frame_id, t.child_frame_id) not in static:
                static[(t.header.frame_id, t.child_frame_id)] = (t.transform.translation.x, t.transform.translation.y, yaw(t.transform.rotation))
    elif tp == '/tf_static':
        for t in deserialize_message(d, st).transforms:
            static[(t.header.frame_id, t.child_frame_id)] = (t.transform.translation.x, t.transform.translation.y, yaw(t.transform.rotation))
# compose base_footprint -> laser frame
def path(frame, target, seen=()):
    if frame == target:
        return []
    for k in static:
        if k[0] == frame and k[1] not in seen:
            r = path(k[1], target, seen + (k[1],))
            if r is not None:
                return [k] + r
    return None


chain = path('base_footprint', meta[4]); x = y = th = 0.0
for k in chain:
    dx, dy, dth = static[k]
    x, y = x + math.cos(th) * dx - math.sin(th) * dy, y + math.sin(th) * dx + math.cos(th) * dy; th += dth
np.savez(sys.argv[2], t=np.array(T), ranges=np.stack(R), angle_min=meta[0], angle_inc=meta[1], rmin=meta[2], rmax=meta[3], laser_xyth=np.array([x, y, th]))
print('scans', len(T), 'beams', R[0].shape, 'laser frame', meta[4], 'chain', chain, 'laser in base_footprint', round(x, 3), round(y, 3), round(th, 3))
