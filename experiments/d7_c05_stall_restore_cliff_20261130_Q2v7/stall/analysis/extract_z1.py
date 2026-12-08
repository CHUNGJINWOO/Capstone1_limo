"""z1 격리 Gazebo rosbag에서 STALL 분석에 필요한 시계열을 CSV로 뽑는다(읽기만, ROS 노드 없음).

왜: STALL 래치의 원인(실제 정체 / 제자리 회전 오판 / 센서·추정 문제)을 가르려면 같은 시간축에서 명령·휠 속도·LiDAR 속도·참값을
    비교해야 한다. 시간축은 rosbag 수신 시각 t_bag [s](첫 메시지 기준)와 메시지의 시뮬 시각(header.stamp 또는 sim_time) [s]이다.
단위: 위치 m, 각 rad, 속도 m/s·rad/s. 좌표: ground_truth·odom 각자의 시작 좌표계(비교는 변화량으로 한다).
사용: python3 -s -B extract_z1.py <bag 폴더> <출력 폴더>
"""
import csv
import json
import math
import sys
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
types = {t.name: t.type for t in reader.get_all_topics_and_types()}
out = Path(sys.argv[2])
out.mkdir(parents=True, exist_ok=True)
rows = {k: [] for k in ('gt', 'odom_nav2', 'cmd_raw', 'cmd', 'stall')}
names = {'/ground_truth/odom': 'gt', '/odom_nav2': 'odom_nav2', '/cmd_vel_raw': 'cmd_raw', '/cmd_vel': 'cmd',
         '/stall_detector/status_json': 'stall'}
t0 = None
sim = None
while reader.has_next():
    topic, data, ts = reader.read_next()
    t0 = ts if t0 is None else t0
    t = (ts - t0) * 1e-9
    if topic == '/clock':
        m = deserialize_message(data, get_message(types[topic]))
        sim = m.clock.sec + m.clock.nanosec * 1e-9
        continue
    key = names.get(topic)
    if key is None:
        continue
    m = deserialize_message(data, get_message(types[topic]))
    if key in ('gt', 'odom_nav2'):
        p, q, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        rows[key].append({'t_bag': t, 'sim': m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, 'x': p.x, 'y': p.y, 'z': p.z,
                          'yaw': yaw, 'vx': v.linear.x, 'vy': v.linear.y, 'wz': v.angular.z})
    elif key in ('cmd_raw', 'cmd'):
        rows[key].append({'t_bag': t, 'sim': sim, 'vx': m.linear.x, 'wz': m.angular.z})
    else:
        d = json.loads(m.data)
        d.update(t_bag=t)
        rows[key].append(d)
for key, items in rows.items():
    if not items:
        continue
    fields = sorted({k for r in items for k in r}, key=lambda k: (k not in ('t_bag', 'sim', 'sim_time'), k))
    with open(out / (key + '.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(items)
    print(key, len(items))
