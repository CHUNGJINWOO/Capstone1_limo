#!/usr/bin/env python3
"""[d49] 압축 RGB-D 주행 bag → 오프라인 지형 분석용 추출(원본 bag 은 읽기 전용).

학습 메모
  * rosbag2 의 sqlite 파일은 `immutable=1` 로 연다. 쓰기·잠금 파일이 생기지 않아 원본이 바뀌지 않는다.
    (녹화 중인 DB 를 직접 읽으면 녹화기가 중단될 수 있으므로, 여기에는 회수를 마친 사본만 넣는다.)
  * 깊이는 2칸 간격으로 줄여 순서대로 한 파일에 이어 쓴다. 전체를 메모리에 올리지 않기 위해서다.
  * 시각은 header stamp(센서 측정 시각)를 쓰고, 수신 시각과의 차(지연)는 따로 남긴다.

사용: source /opt/ros/humble/setup.bash && /usr/bin/python3 -s -B extract.py <bag 폴더> <출력 폴더(새로)>
출력: depth_s2.u16(장당 200×320, mm) · series.npz(imu, odom, ekf, map_odom, frame 시각) · meta.json(내부 파라미터·정적 TF)
"""
import glob
import json
import math
import sqlite3
import sys
from pathlib import Path

import cv2
import numpy as np
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, CompressedImage, Imu, LaserScan
from tf2_msgs.msg import TFMessage

STRIDE = 2


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def main(bag, out):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=False)          # 기존 결과를 덮어쓰지 않는다
    dbs = sorted(glob.glob(bag + '/*.db3'), key=lambda s: int(s.rsplit('_', 1)[1].split('.')[0]))
    series = {k: [] for k in ('imu', 'odom', 'ekf', 'map_odom', 'frames', 'scan_t')}
    scans, static, meta, bad = [], {}, {}, []
    depth_file = open(out / 'depth_s2.u16', 'wb')
    for db in dbs:
        c = sqlite3.connect(f'file:{db}?mode=ro&immutable=1', uri=True)
        names = {i: n for i, n in c.execute('select id,name from topics')}
        try:
            for tid, recv, data in c.execute('select topic_id,timestamp,data from messages order by id'):
                n, recv = names[tid], recv * 1e-9
                if n == '/imu':
                    m = deserialize_message(data, Imu)
                    a, g = m.linear_acceleration, m.angular_velocity
                    series['imu'].append((stamp(m), recv, a.x, a.y, a.z, g.x, g.y, g.z))
                elif n in ('/odom', '/odometry/filtered'):
                    m = deserialize_message(data, Odometry)
                    p, tw = m.pose.pose, m.twist.twist
                    series['odom' if n == '/odom' else 'ekf'].append(
                        (stamp(m), recv, p.position.x, p.position.y, yaw(p.orientation), tw.linear.x, tw.angular.z))
                elif n in ('/tf', '/tf_static'):
                    for tr in deserialize_message(data, TFMessage).transforms:
                        t, q = tr.transform.translation, tr.transform.rotation
                        if n == '/tf_static':
                            static[tr.child_frame_id] = (tr.header.frame_id, [t.x, t.y, t.z], [q.x, q.y, q.z, q.w])
                        elif tr.header.frame_id == 'map' and tr.child_frame_id == 'odom':
                            series['map_odom'].append((stamp(tr), recv, t.x, t.y, yaw(q)))
                elif n == '/rec/camera_info' and 'k' not in meta:
                    m = deserialize_message(data, CameraInfo)
                    meta.update(k=list(m.k), width=m.width, height=m.height, camera_frame=m.header.frame_id, d=list(m.d))
                elif n == '/rec/depth/compressed':
                    m = deserialize_message(data, CompressedImage)
                    img = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_UNCHANGED)
                    if img is None or img.dtype != np.uint16 or img.shape != (400, 640):
                        bad.append((stamp(m), None if img is None else str(img.shape)))
                        continue
                    depth_file.write(img[::STRIDE, ::STRIDE].tobytes())
                    series['frames'].append((stamp(m), recv))
                elif n == '/scan':
                    m = deserialize_message(data, LaserScan)
                    series['scan_t'].append((stamp(m), recv, m.angle_min, m.angle_increment))
                    scans.append(np.asarray(m.ranges, np.float32))
        except sqlite3.DatabaseError as e:
            bad.append((db, str(e)))
        c.close()
    depth_file.close()
    width = max(map(len, scans)) if scans else 0
    packed = np.full((len(scans), width), np.nan, np.float32)
    for i, r in enumerate(scans):
        packed[i, :len(r)] = r
    np.savez_compressed(out / 'series.npz', scans=packed, **{k: np.asarray(v, np.float64) for k, v in series.items()})
    meta.update(static=static, stride=STRIDE, shape=[200, 320], bag=bag, dbs=len(dbs), bad=bad[:20], bad_count=len(bad),
                counts={k: len(v) for k, v in series.items()})
    (out / 'meta.json').write_text(json.dumps(meta, indent=1))
    print(json.dumps(meta['counts']), 'bad', len(bad))
    if not series['frames'] or not series['imu']:
        sys.exit('깊이 또는 IMU 가 없음: 분석에 쓸 수 없다')


if __name__ == '__main__':
    main(*sys.argv[1:])
