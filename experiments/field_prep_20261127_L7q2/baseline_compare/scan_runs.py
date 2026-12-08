#!/usr/bin/env python3
"""기존 실차 bag 의 읽기 전용 요약: 길이, 구동 입력(/limo_driver/cmd_vel 또는 /cmd_vel) 비영 수, wheel odom 이동 거리, 마지막 지도 크기."""
import math, sys, json
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
for bag in sys.argv[1:]:
    try:
        r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
        types = {t.name: t.type for t in r.get_all_topics_and_types()}
        want = [t for t in ('/cmd_vel', '/limo_driver/cmd_vel', '/cmd_vel_locked', '/cmd_vel_raw', '/odom', '/map') if t in types]
        r.set_filter(rosbag2_py.StorageFilter(topics=want))
        nz = {}; n = {}; dist = 0.0; last = None; mp = None; t0 = t1 = None
        while r.has_next():
            topic, data, t = r.read_next(); t0 = t0 or t; t1 = t
            n[topic] = n.get(topic, 0) + 1
            m = deserialize_message(data, get_message(types[topic]))
            if topic.endswith('cmd_vel') or topic in ('/cmd_vel_locked', '/cmd_vel_raw'):
                nz[topic] = nz.get(topic, 0) + int(abs(m.linear.x) > 1e-3 or abs(m.angular.z) > 1e-3)
            elif topic == '/odom':
                p = (m.pose.pose.position.x, m.pose.pose.position.y)
                if last: dist += math.dist(last, p)
                last = p
            elif topic == '/map':
                mp = (m.info.width, m.info.height, sum(1 for v in m.data if v >= 0))
        print(json.dumps({'bag': bag.split('Capstone1_limo/')[-1], 's': round((t1 - t0) / 1e9) if t0 else 0, 'nonzero': {k: f'{nz.get(k, 0)}/{n.get(k, 0)}' for k in nz}, 'odom_m': round(dist, 1), 'map_w_h_known': mp}, ensure_ascii=False), flush=True)
    except Exception as e:
        print(json.dumps({'bag': bag, 'error': f'{type(e).__name__}: {str(e)[:150]}'}))
