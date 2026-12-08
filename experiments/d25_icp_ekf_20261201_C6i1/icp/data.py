"""실기록 읽기(읽기 전용): scan(헤더 stamp), imu gyro_z, wheel, 기록된 ICP."""
from types import SimpleNamespace
import math
import numpy as np


def load(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    ty = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = [t for t in ('/scan', '/imu', '/odom', '/odometry/lidar_odom') if t in ty]
    r.set_filter(rosbag2_py.StorageFilter(topics=want))
    cls = {t: get_message(ty[t]) for t in want}
    scans, imu, odom, icp = [], [], [], []
    while r.has_next():
        n, raw, _ = r.read_next()
        m = deserialize_message(raw, cls[n])
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if n == '/scan':
            scans.append(SimpleNamespace(t=t, ranges=np.asarray(m.ranges, np.float32), angle_min=m.angle_min, angle_increment=m.angle_increment,
                                         range_min=m.range_min, range_max=m.range_max))
        elif n == '/imu':
            imu.append((t, m.angular_velocity.z))
        elif n == '/odom':
            odom.append((t, m.twist.twist.linear.x, m.twist.twist.angular.z))
        else:
            p, q = m.pose.pose.position, m.pose.pose.orientation
            icp.append((t, p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)), m.twist.twist.linear.x))
    scans.sort(key=lambda s: s.t)
    return scans, np.array(sorted(imu)).reshape(-1, 2), np.array(sorted(odom)).reshape(-1, 3), sorted(icp)


def gyro_between(imu, t0, t1):
    """t0~t1의 gyro_z 적분. 표본이 끊기면 None."""
    if len(imu) < 2 or t1 <= t0:
        return None
    i, j = np.searchsorted(imu[:, 0], (t0, t1))
    if i == 0 or j >= len(imu):
        return None
    ts = np.concatenate(([t0], imu[i:j, 0], [t1]))
    if np.diff(imu[i - 1:j + 1, 0]).max() > 0.05:
        return None
    return float(np.trapz(np.interp(ts, imu[:, 0], imu[:, 1]), ts))
