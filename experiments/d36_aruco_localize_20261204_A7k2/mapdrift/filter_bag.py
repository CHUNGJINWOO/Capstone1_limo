#!/usr/bin/env python3
"""원본 bag(읽기만)에서 SLAM 재생 입력만 새 bag 으로 뽑는다: /scan_slam, /tf(map→odom 제외), /tf_static. 사용: filter_bag.py <원본 폴더> <새 폴더>"""
import sys
import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from tf2_msgs.msg import TFMessage

src, dst = sys.argv[1:3]
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=src, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
w = rosbag2_py.SequentialWriter()
w.open(rosbag2_py.StorageOptions(uri=dst, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
keep = {'/scan_slam', '/tf', '/tf_static'}
for t in r.get_all_topics_and_types():
    if t.name in keep:
        w.create_topic(t)
count = {}
while r.has_next():
    topic, data, stamp = r.read_next()
    if topic not in keep:
        continue
    if topic == '/tf':
        m = deserialize_message(data, TFMessage)
        m.transforms = [t for t in m.transforms if not (t.header.frame_id.lstrip('/') == 'map')]
        if not m.transforms:
            continue
        data = serialize_message(m)
    w.write(topic, data, stamp)
    count[topic] = count.get(topic, 0) + 1
print(count)
assert count.get('/scan_slam', 0) > 100
