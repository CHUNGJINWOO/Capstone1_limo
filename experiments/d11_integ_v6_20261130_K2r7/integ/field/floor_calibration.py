"""[Depth 보정] 빈 평평한 바닥을 본 정지 기록에서 카메라 높이·기울기를 추정한다(rosbag 읽기 전용, 값은 제안일 뿐).

사용(ROS source 뒤): python3 -s -B integ/field/floor_calibration.py <bag 폴더>
방법: Depth 화소를 CameraInfo로 3차원 점으로 바꾸고 기록의 TF로 base_footprint에 옮긴 뒤, 화면 아래 40 %·거리 0.35~1.6 m의 점에
      평면 z = a·x + b·y + c 를 반복(잔차 3 cm 밖 제외)으로 맞춘다. 바닥이 z = 0이 되려면 필요한 camera_z·camera_pitch를 낸다.
전제·한계: 로봇 앞 바닥이 비어 있고 평평해야 한다. 맞춘 점의 비율이 낮으면 INCONCLUSIVE. Depth 거리 척도가 틀리면(11-13 약 0.91배)
      추정도 같은 비율로 틀린다. 줄자 측정이 아니다. 값은 자동으로 적용하지 않는다.
계산: 지금 TF의 camera_z = z0, 맞춘 평면의 카메라 위치(x_c)에서의 높이 = a·x_c + c (음수면 바닥이 아래에 있다)
      제안 camera_z = z0 − (a·x_c + c),  제안 camera_pitch = 지금 pitch + atan(a)   (아래로 기울면 +)
"""
import importlib.util
import math
import sys
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image
from tf2_msgs.msg import TFMessage

spec = importlib.util.spec_from_file_location('c', Path(__file__).resolve().parents[1] / 'depth_lidar_consistency.py')
C = importlib.util.module_from_spec(spec)
spec.loader.exec_module(C)


def main(path):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    tf, depths, info, k = {}, [], None, 0
    while r.has_next() and len(depths) < 20:
        topic, data, _ = r.read_next()
        if topic in ('/tf', '/tf_static'):
            for x in deserialize_message(data, TFMessage).transforms:
                tf[x.child_frame_id] = (x.header.frame_id, C.matrix(x.transform))
        elif topic == '/camera/depth/image_raw':
            k += 1
            if k % 10 == 0:
                depths.append(deserialize_message(data, Image))
        elif topic == '/camera/depth/camera_info' and info is None:
            info = deserialize_message(data, CameraInfo)
    if info is None or len(depths) < 5:
        print('INCONCLUSIVE depth 영상', len(depths), 'camera_info', info is not None)
        return 3

    def chain(frame, stop):
        m = np.eye(4)
        while frame != stop:
            parent, t = tf[frame]
            m, frame = t @ m, parent
        return m
    cam = chain(depths[0].header.frame_id, 'base_footprint')
    mount = chain('camera_link', 'base_footprint')
    pts = []
    for img in depths:
        z = np.frombuffer(bytes(img.data), np.uint16).reshape(img.height, img.width)[::4, ::4] * 1e-3
        v, u = np.mgrid[0:img.height:4, 0:img.width:4]
        ok = (z > 0.3) & (z < 2.0) & (v > img.height * 0.6)
        p = np.stack([(u[ok] - info.k[2]) * z[ok] / info.k[0], (v[ok] - info.k[5]) * z[ok] / info.k[4], z[ok], np.ones(ok.sum())])
        b = (cam @ p)[:3].T
        pts.append(b[(b[:, 0] > 0.35) & (b[:, 0] < 1.6)])
    q = np.vstack(pts)
    if len(q) < 3000:
        print('INCONCLUSIVE 바닥 후보 점', len(q))
        return 3
    keep = np.abs(q[:, 2] - np.median(q[:, 2])) < 0.15
    for _ in range(8):
        A = np.c_[q[keep, 0], q[keep, 1], np.ones(keep.sum())]
        coef = np.linalg.lstsq(A, q[keep, 2], rcond=None)[0]
        res = q[:, 2] - (coef[0] * q[:, 0] + coef[1] * q[:, 1] + coef[2])
        keep = np.abs(res) < 0.03
    a, b_, c = coef
    share = keep.mean()
    pitch_now = math.asin(max(-1.0, min(1.0, -mount[2, 0])))
    x_c, z0 = mount[0, 3], mount[2, 3]
    # 좌우 기울기(roll): 지금 TF의 값에서, 맞춘 평면의 좌우 경사 b만큼 되돌린다(오른쪽이 내려가면 + → 바닥이 왼쪽(+y)에서 낮아 보여 b<0).
    roll_now = math.atan2(mount[2, 1], mount[2, 2])
    roll_new = roll_now - math.atan(b_)
    floor_at_cam = a * x_c + b_ * mount[1, 3] + c
    print('TF 지금: camera_link z %.3f m (base_footprint 기준), pitch %.3f rad' % (z0, pitch_now))
    print('바닥 평면: z = %.4f x %+.4f y %+.4f   (점 %d, 맞춘 비율 %.0f %%, 잔차 rms %.1f mm)'
          % (a, b_, c, len(q), 100 * share, 1000 * float(np.sqrt(np.mean(res[keep] ** 2)))))
    print('  바닥 높이(카메라 아래) %.3f m, 기울기 %.2f deg, 1 m 앞 바닥 z %+.3f m' % (floor_at_cam, math.degrees(math.atan(a)), a + c))
    if share < 0.6:
        print('INCONCLUSIVE 평면에 맞는 점이 적다(앞이 비어 있지 않거나 평평하지 않다)')
        return 3
    print('주의: 아래 높이는 base_footprint 기준 전체 높이다. D5_BASE_Z를 쓰면 D5_CAMERA_Z = 이 값 − D5_BASE_Z.')
    print('제안(적용 전 사람 확인): camera_z:=%.3f camera_pitch:=%.3f'
          % (z0 - floor_at_cam, pitch_now + math.atan(a)))
    print('좌우 기울기 제안 camera_roll:=%.3f (%.2f deg). 바닥만으로는 x·y·yaw를 알 수 없다.' % (roll_new, math.degrees(roll_new)))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1]))
