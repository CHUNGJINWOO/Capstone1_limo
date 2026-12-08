"""[EKF 분석] bag 읽기(헤더 stamp·수신 시각)와 스캔 전방 정보. 읽기 전용."""
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
REPO = ROOT.parents[2]
sys.path.insert(0, str(ROOT / 'src'))
import ekf_adapter_core as core                                       # noqa: E402  (Claude-04 후보의 사본)

R = 'local_data/robot_originals_20261122/limo-real-auto-mapping__'
L = 'local_data/raw_results/limo_runs/'
# 개발: 임계값·값을 정할 때 보는 기록(Claude-03의 STALL 개발 목록). 분리: 값을 고정한 뒤에만 본다
#   (auto_map_full 은 STALL 분리 평가에서 이미 신호를 봤다 — EKF 값 조정에는 쓰지 않았지만 완전히 새 자료는 아니다).
DEV_DRIVE = [R + '20261113_run_%03d/bag/bag_0.db3' % n for n in (10, 16, 19, 20)] + [
    L + '20261119_auto_map_resumed/rosbag/limo_run_bag_resumed_0.db3', L + '20261119_auto_map_01/rosbag/rosbag_0.db3',
    L + '20261119_auto_map_02/rosbag/rosbag_0.db3', L + '20261119_auto_map_full_02/rosbag/rosbag_0.db3']
HELD_DRIVE = [L + '20261119_auto_map_full/rosbag/limo_run_bag_0.db3', R + '20261113_run_021/bag/bag_0.db3']


def read(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(REPO / path), storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = [t for t in ('/odom', '/imu', '/odometry/lidar_odom', '/scan') if t in types]
    r.set_filter(rosbag2_py.StorageFilter(topics=want))
    cls = {t: get_message(types[t]) for t in want}
    d = {'wheel': [], 'imu': [], 'icp': [], 'info': []}
    while r.has_next():
        name, raw, ts = r.read_next()
        m = deserialize_message(raw, cls[name])
        t = ts * 1e-9
        h = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if name == '/odom':
            d['wheel'].append((h, t, m.twist.twist.linear.x, m.twist.twist.linear.y))
        elif name == '/imu':
            d['imu'].append((h, t, m.angular_velocity.z))
        elif name == '/odometry/lidar_odom':
            p, q, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
            d['icp'].append((h, t, v.linear.x, v.linear.y, v.angular.z, p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
        else:
            info = core.forward_information(m.ranges, m.angle_min, m.angle_increment, m.range_min, m.range_max)
            d['info'].append((h, t, np.nan if info is None else info))
    return {k: np.array(sorted(v)) for k, v in d.items() if v}
