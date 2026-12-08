#!/usr/bin/env python3
"""원본 bag(읽기만)에서 재생 입력만 새 bag 으로 뽑는다. 사용(ROS setup 셸): filter_bag.py <원본 폴더> <새 폴더> replay|launch

학습 메모
  * replay: cartographer 에 직접 먹인다. /scan·/imu·/odometry/filtered 와 녹화된 TF(odom->base_footprint)를 그대로 쓰고,
    SLAM Toolbox 가 냈던 map->* TF 와 /map 은 뺀다(map->odom 발행자는 시험 대상 하나여야 한다).
  * launch: 실차 launch 를 시험할 때 쓴다. EKF 가 odom TF 를 새로 만들어야 하므로 /tf 와 /odometry/filtered 를 모두 뺀다.
  * /scan_slam 은 cartographer 가 쓰지 않는다. 지표 계산(같은 스캔 끝점)용으로 남긴다.
"""
import sys
import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from tf2_msgs.msg import TFMessage

src, dst, mode = sys.argv[1:4]
keep = {'replay': {'/scan', '/scan_slam', '/imu', '/odom', '/odometry/filtered', '/tf', '/tf_static'},
        'launch': {'/scan', '/imu', '/odom', '/tf_static'}}[mode]
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=src, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
w = rosbag2_py.SequentialWriter()
w.open(rosbag2_py.StorageOptions(uri=dst, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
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
        m.transforms = [t for t in m.transforms if t.header.frame_id.lstrip('/') != 'map']
        if not m.transforms:
            continue
        data = serialize_message(m)
    w.write(topic, data, stamp)
    count[topic] = count.get(topic, 0) + 1
print(count)
missing = [t for t in keep if count.get(t, 0) == 0]
assert not missing, '필수 토픽 없음: %s' % missing
assert count['/scan'] > 100 and count['/imu'] > 1000
