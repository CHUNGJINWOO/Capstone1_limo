"""[바닥 오표시 점검] 실차의 빈 바닥 정지 기록에 카메라 높이·기울기 후보를 적용해, 기존 Depth 필터가 바닥을 장애물로 보는 비율을 센다.

사용(ROS source 뒤): floor_false_obstacle_check.py <저장소 루트> <bag 폴더>...   (bag 읽기 전용, 후보값은 확정값이 아니다)
총 높이 = base_footprint_z + camera_z. 필터 함수는 운영 코드(filtering.filter_points)를 그대로 부른다.
"""
import math
import sys
from types import SimpleNamespace as NS

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image

root = sys.argv[1]
sys.path.insert(0, root + '/capstone_ws/src/limo_depth_obstacles')
from limo_depth_obstacles.filtering import filter_points  # noqa: E402


def qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


OPT = (-0.5, 0.5, -0.5, 0.5)          # camera_link → depth optical (기록의 동적 TF와 같다)
for bag in sys.argv[2:]:
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/camera/depth/image_raw', '/camera/depth/camera_info']))
    info, imgs, k = None, [], 0
    while r.has_next() and len(imgs) < 20:
        topic, data, _ = r.read_next()
        if topic.endswith('camera_info'):
            info = info or deserialize_message(data, CameraInfo)
        else:
            k += 1
            if k % 10 == 0:
                imgs.append(deserialize_message(data, Image))
    print(bag.split('/')[-2][-40:], 'frames', len(imgs))
    if info is None or len(imgs) < 5:
        print('  INCONCLUSIVE')
        continue
    pts = []
    for img in imgs:
        z = np.frombuffer(bytes(img.data), np.uint16).reshape(img.height, img.width)[::4, ::4] * 1e-3
        v, u = np.mgrid[0:img.height:4, 0:img.width:4]
        ok = z > 0
        pts.append(np.stack([(u[ok] - info.k[2]) * z[ok] / info.k[0], (v[ok] - info.k[5]) * z[ok] / info.k[4], z[ok]], 1))
    cloud = np.vstack(pts)
    for label, height, pitch in (('현재 설정 0.03/0', 0.03, 0.0), ('0.19, pitch 0', 0.19, 0.0), ('0.19, pitch 0.032', 0.19, 0.032),
                                 ('0.19, pitch 0.050', 0.19, 0.050), ('0.185, pitch 0.032', 0.185, 0.032)):
        mount = (0.0, math.sin(pitch / 2), 0.0, math.cos(pitch / 2))
        q = qmul(mount, OPT)
        tr = NS(translation=NS(x=0.084, y=0.0, z=height), rotation=NS(x=q[0], y=q[1], z=q[2], w=q[3]))
        obs, valid, c = filter_points(cloud, tr, 0.20, 2.50, 0.025, 0.35, 0.19)
        dist = np.linalg.norm(obs, axis=1) if len(obs) else np.array([])
        print('  %-20s valid %6d obstacle %6d (%.1f%%) | 장애물 점 거리 p5 %s m'
              % (label, c['valid_points'], c['obstacle_points'], 100 * c['obstacle_points'] / max(c['valid_points'], 1),
                 '%.2f' % np.percentile(dist, 5) if len(dist) else '-'))
