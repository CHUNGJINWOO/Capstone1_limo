"""[Depth 거리 정확도] 줄자로 거리를 잰 정면 표적의 정지 기록에서 Depth와 LiDAR 값을 줄자 값과 비교한다(rosbag 읽기 전용).

사용(ROS source 뒤): python3 -s -B depth_range_check.py <bag 폴더> --truth <렌즈 앞면→표적 면 [m]> [--lidar-truth <LiDAR 중심→표적 면 [m]>]
표적: 폭 0.3 m·높이 0.25 m 이상의 평평하고 빛 반사가 적은 면을 카메라 정면에 수직으로 놓는다. 바닥은 평평해야 한다.
방법: Depth는 영상 가운데 창(가로 ±40 화소, 세로 ±30 화소)의 광축 거리(z) 중앙값 — TF를 쓰지 않는다.
      LiDAR는 laser_link 기준 정면(기록의 TF yaw 보정) ±3° 거리의 중앙값.
한계: 표적이 가운데 창을 채우지 않거나 기울어지면 값이 틀린다(퍼짐이 크면 INCONCLUSIVE). 렌즈 앞면과 센서의 실제 거리 원점은
      수 mm~cm 다를 수 있어, 한 거리만으로는 척도와 고정 오차를 가를 수 없다 — 0.5·1.0·1.5·2.0 m처럼 여러 거리에서 재서 본다.
      합격선은 정하지 않는다.
"""
import argparse
import math
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image, LaserScan
from tf2_msgs.msg import TFMessage

HALF_U, HALF_V, FRONT_DEG = 40, 30, 3.0


def read(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/camera/depth/image_raw', '/scan', '/tf', '/tf_static']))
    depths, scans, tf = [], [], {}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == '/camera/depth/image_raw':
            depths.append(deserialize_message(data, Image))
        elif topic == '/scan':
            scans.append(deserialize_message(data, LaserScan))
        else:
            for x in deserialize_message(data, TFMessage).transforms:
                q = x.transform.rotation
                tf[x.child_frame_id] = (x.header.frame_id, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
    return depths, scans, tf


def depth_center(img):
    """영상 가운데 창의 유효 화소 거리[m]와 유효 비율. 16UC1(mm)만 받는다."""
    if img.encoding not in ('16UC1', 'mono16'):
        raise ValueError('지원하지 않는 Depth 형식: %s' % img.encoding)
    z = np.frombuffer(bytes(img.data), '>u2' if img.is_bigendian else '<u2').reshape(img.height, img.step // 2)[:, :img.width]
    cu, cv = img.width // 2, img.height // 2
    win = z[cv - HALF_V:cv + HALF_V, cu - HALF_U:cu + HALF_U]
    good = win[win > 0]
    return good.astype(float) * 1e-3, good.size / win.size


def front_ranges(scan, yaw):
    r = np.asarray(scan.ranges, float)
    a = scan.angle_min + np.arange(r.size) * scan.angle_increment + yaw
    a = np.arctan2(np.sin(a), np.cos(a))
    ok = (np.abs(a) <= math.radians(FRONT_DEG)) & np.isfinite(r) & (r > scan.range_min) & (r < scan.range_max)
    return r[ok]


def yaw_to(tf, frame, root='base_link'):
    total = 0.0
    for _ in range(12):
        if frame == root:
            return total
        if frame not in tf:
            return None
        frame, yaw = tf[frame]
        total += yaw
    return None


def report(name, values, truth):
    med = float(np.median(values))
    iqr = float(np.percentile(values, 75) - np.percentile(values, 25))
    text = '%-6s median %.3f m  IQR %.3f m  n=%d' % (name, med, iqr, values.size)
    if truth is not None:
        text += '  truth %.3f m  error %+.3f m  ratio %.3f' % (truth, med - truth, med / truth)
    print(text)
    return iqr <= max(0.03 * med, 0.015)


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument('bag')
    p.add_argument('--truth', type=float, required=True)
    p.add_argument('--lidar-truth', type=float)
    a = p.parse_args(argv)
    if not (0.2 <= a.truth <= 4.0):
        p.error('--truth는 0.2~4.0 m')
    depths, scans, tf = read(a.bag)
    if len(depths) < 10 or len(scans) < 10:
        print('INCONCLUSIVE depth %d frames, scan %d (각 10 이상 필요)' % (len(depths), len(scans)))
        return 3
    parts = [depth_center(m) for m in depths]
    fill = float(np.median([f for _, f in parts]))
    d = np.concatenate([v for v, _ in parts])
    yaw = yaw_to(tf, scans[0].header.frame_id)
    if yaw is None:
        print('INCONCLUSIVE 기록에 %s의 TF가 없어 정면 방향을 알 수 없다' % scans[0].header.frame_id)
        return 3
    lidar = np.concatenate([front_ranges(s, yaw) for s in scans])
    print('depth frames %d (가운데 창 유효 화소 %.0f %%), scans %d, scan yaw %.1f deg' % (len(depths), 100 * fill, len(scans), math.degrees(yaw)))
    if d.size < 100 or lidar.size < 10:
        print('INCONCLUSIVE 유효 값 부족 depth %d lidar %d' % (d.size, lidar.size))
        return 3
    ok_d = report('depth', d, a.truth)
    ok_l = report('lidar', lidar, a.lidar_truth)
    if fill < 0.5 or not ok_d or not ok_l:
        print('INCONCLUSIVE 가운데 창의 유효 화소가 적거나 값의 퍼짐이 크다(표적 위치·기울기 확인)')
        return 3
    print('MEASURED (합격 판정 아님)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
