"""[Depth 정합] 같은 실차 정적 기록에서 Depth 점과 LiDAR 거리를 base_footprint 좌표에서 비교한다(rosbag 읽기 전용).

사용(ROS source 뒤): python3 -s -B integ/depth_lidar_consistency.py <bag 폴더>
방법: Depth 영상을 CameraInfo로 3차원 점으로 바꾸고 기록에 있는 TF(정적 + 카메라 동적 고정 변환)로 base_footprint에 옮긴다.
      LiDAR 높이 ±2 cm인 Depth 점만 골라 LiDAR 원점 기준 방위 1° 칸마다 거리 중앙값을 만들고, 같은 칸의 LiDAR 거리와 비교한다.
한계: 두 센서가 같은 면을 보지 않는 칸(가림·모서리)이 섞인다. 장착 보정은 기록의 TF 값을 그대로 쓰며 줄자 기준이 없다 —
      차이가 있어도 어느 센서가 맞는지는 이 비교로 알 수 없다.
"""
import collections
import math
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from tf2_msgs.msg import TFMessage


def matrix(t):
    q, p = t.rotation, t.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    m = np.eye(4)
    m[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    m[:3, 3] = [p.x, p.y, p.z]
    return m


def main(path):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    tf, scans, depths, info = {}, [], [], None
    k = 0
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic in ('/tf', '/tf_static'):
            for x in deserialize_message(data, TFMessage).transforms:
                tf[x.child_frame_id] = (x.header.frame_id, matrix(x.transform))
        elif topic == '/scan':
            scans.append(deserialize_message(data, LaserScan))
        elif topic == '/camera/depth/image_raw':
            k += 1
            if k % 20 == 0:
                depths.append(deserialize_message(data, Image))
        elif topic == '/camera/depth/camera_info' and info is None:
            info = deserialize_message(data, CameraInfo)
    if info is None or len(depths) < 5 or len(scans) < 20:
        print('INCONCLUSIVE depth', len(depths), 'scan', len(scans), 'info', info is not None)
        return 3

    def to_base(frame):
        m = np.eye(4)
        for _ in range(12):
            if frame == 'base_footprint':
                return m
            parent, t = tf[frame]
            m, frame = t @ m, parent
        raise KeyError(frame)
    cam, laser = to_base(depths[0].header.frame_id), to_base(scans[0].header.frame_id)
    lz, lx = laser[2, 3], laser[:2, 3]
    fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
    u, v = np.meshgrid(np.arange(info.width), np.arange(info.height))
    bins_d = collections.defaultdict(list)
    for img in depths:
        z = np.frombuffer(bytes(img.data), np.uint16).reshape(img.height, img.width).astype(float) * 1e-3
        ok = (z > 0.25) & (z < 3.0)
        pts = np.stack([(u[ok] - cx) * z[ok] / fx, (v[ok] - cy) * z[ok] / fy, z[ok], np.ones(ok.sum())])
        b = cam @ pts
        near = np.abs(b[2] - lz) <= 0.02
        dx, dy = b[0, near] - lx[0], b[1, near] - lx[1]
        ang, rng = np.degrees(np.arctan2(dy, dx)).astype(int), np.hypot(dx, dy)
        for a in np.unique(ang):
            sel = rng[ang == a]
            if len(sel) >= 5:
                bins_d[int(a)].append(float(np.percentile(sel, 20)))       # 가까운 면
    bins_l = collections.defaultdict(list)
    yaw = math.atan2(laser[1, 0], laser[0, 0])
    for s in scans[::5]:
        for i, dist in enumerate(s.ranges):
            if s.range_min < dist < 3.0 and math.isfinite(dist):
                a = math.degrees(s.angle_min + i * s.angle_increment + yaw)
                bins_l[int(math.trunc((a + 180) % 360 - 180))].append(dist)
    pairs = [(a, float(np.median(bins_d[a])), float(np.median(bins_l[a]))) for a in sorted(bins_d) if a in bins_l]
    if len(pairs) < 5:
        print('INCONCLUSIVE 겹치는 방위 칸', len(pairs))
        return 3
    ratio = np.array([d / l for _, d, l in pairs])
    diff = np.array([d - l for _, d, l in pairs])
    close = np.abs(diff) < 0.3                                              # 같은 면으로 볼 수 있는 칸
    print('laser_height_m %.3f | depth frames %d | scans %d | bearing bins %d (|차이|<0.3 m: %d)' % (lz, len(depths), len(scans), len(pairs), close.sum()))
    print('all bins    : depth/lidar p25 %.3f p50 %.3f p75 %.3f | depth-lidar p50 %.3f m' % (*np.percentile(ratio, [25, 50, 75]), np.median(diff)))
    if close.sum() >= 5:
        print('close bins  : depth/lidar p25 %.3f p50 %.3f p75 %.3f | depth-lidar p50 %.3f m | lidar 거리 %.2f~%.2f m'
              % (*np.percentile(ratio[close], [25, 50, 75]), np.median(diff[close]),
                 min(l for (_, _, l), c in zip(pairs, close) if c), max(l for (_, _, l), c in zip(pairs, close) if c)))
        for lo, hi in ((0.25, 0.8), (0.8, 1.5), (1.5, 3.0)):
            sel = [d / l for (_, d, l), c in zip(pairs, close) if c and lo <= l < hi]
            if sel:
                print('   range %.2f-%.2f m: n=%d ratio p50 %.3f' % (lo, hi, len(sel), np.median(sel)))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1]))
