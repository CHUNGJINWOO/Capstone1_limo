"""[v6s2 후속] 개발 기록에서 순이동 판정이 래치한 시각 주변의 스캔 관측성·정합 품질·바퀴/명령을 정상 구간과 비교한다(읽기 전용, 값 조정 없음).
사용(ROS source): python3 -s -B event_scan.py <bag> <시각 s> ... (첫 LiDAR odom 기준)"""
import math
import sys
from pathlib import Path

import numpy as np
import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'candidate/safety'))
import stall_motion as M  # noqa: E402

path = sys.argv[1]
types = {'/odometry/lidar_odom': Odometry, '/scan': LaserScan, '/diagnostics/f4_latency': Float32MultiArray}
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
data = {k: [] for k in types}
while r.has_next():
    topic, raw, rx = r.read_next()
    m = deserialize_message(raw, types[topic])
    t = rx * 1e-9 if topic == '/diagnostics/f4_latency' else m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    data[topic].append((t, m))
t0 = data['/odometry/lidar_odom'][0][0]


def window(key, a, b):
    return [m for t, m in data[key] if t0 + a <= t <= t0 + b]


def info(scans):
    vals = [M.forward_information(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max) for s in scans]
    vals = [v for v in vals if v is not None]
    return np.median(vals) if vals else math.nan


allv = [M.forward_information(m.ranges, m.angle_min, m.angle_increment, m.range_min, m.range_max) for t, m in data['/scan'][::5]]
allv = np.array([v for v in allv if v is not None])
print(path.split('/')[-2], '전체 전방 정보 p10/50/90 = %.4f %.4f %.4f' % tuple(np.percentile(allv, (10, 50, 90))))
for at in map(float, sys.argv[2:]):
    scans = window('/scan', at - 1.5, at)
    diag = window('/diagnostics/f4_latency', at - 1.5, at)
    odo = window('/odometry/lidar_odom', at - 1.5, at)
    disp = math.hypot(odo[-1].pose.pose.position.x - odo[0].pose.pose.position.x, odo[-1].pose.pose.position.y - odo[0].pose.pose.position.y) if len(odo) > 1 else math.nan
    inl = np.median([d.data[3] for d in diag if len(d.data) > 3]) if diag else math.nan
    gap = np.max(np.diff([t for t, _ in data['/odometry/lidar_odom'] if t0 + at - 1.5 <= t <= t0 + at])) if len(odo) > 1 else math.nan
    print('  t=%6.1f 순이동 %.3f m | 전방 정보 %.4f | inlier 중앙 %.0f | odom 최대 간격 %.2f s | 스캔 %d' % (at, disp, info(scans), inl, gap, len(scans)))
