"""[바닥 보정 도구 시험] 알려진 높이·pitch·roll의 카메라가 본 평평한 바닥을 합성해, 도구의 제안값과 부호를 확인한다(ROS source 필요).

합성 조건: 바닥 기준 카메라 높이 0.19 m, 기록의 TF는 camera_z 0.03·기울기 0(현장 기본값). 도구는 0.19와 주어진 기울기를 되찾아야 한다.
"""
import contextlib
import io
import math
import re
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
import rosbag2_py
from geometry_msgs.msg import TransformStamped
from rclpy.serialization import serialize_message
from sensor_msgs.msg import CameraInfo, Image
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'integ/field'))
import floor_calibration as C  # noqa: E402

W, H, F = 640, 400, 460.0
OPT = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])       # 광학 → camera_link


def tf(parent, child, xyz=(0.0, 0.0, 0.0), q=(0.0, 0.0, 0.0, 1.0)):
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = parent, child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = xyz
    t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
    return t


def render(height, pitch, roll):
    cp, sp, cr, sr = math.cos(pitch), math.sin(pitch), math.cos(roll), math.sin(roll)
    mount = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]) @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    v, u = np.mgrid[0:H, 0:W]
    rays = np.stack([(u - W / 2) / F, (v - H / 2) / F, np.ones_like(u, float)], -1)      # 광축 거리 1 기준
    body = rays @ (mount @ OPT).T
    with np.errstate(divide='ignore'):
        z = np.where(body[..., 2] < -1e-6, -height / body[..., 2], 0.0)
    return np.where((z > 0.2) & (z < 4.0), np.round(z * 1000), 0).astype('<u2')


def make_bag(path, height, pitch, roll):
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    for name, kind in (('/camera/depth/image_raw', 'sensor_msgs/msg/Image'), ('/camera/depth/camera_info', 'sensor_msgs/msg/CameraInfo'),
                       ('/tf_static', 'tf2_msgs/msg/TFMessage')):
        w.create_topic(rosbag2_py.TopicMetadata(name=name, type=kind, serialization_format='cdr'))
    w.write('/tf_static', serialize_message(TFMessage(transforms=[
        tf('base_footprint', 'base_link'), tf('base_link', 'camera_link', (0.084, 0.0, 0.03)),
        tf('camera_link', 'camera_depth_optical_frame', q=(-0.5, 0.5, -0.5, 0.5))])), 1)
    info = CameraInfo(width=W, height=H)
    info.k = [F, 0.0, W / 2, 0.0, F, H / 2, 0.0, 0.0, 1.0]
    w.write('/camera/depth/camera_info', serialize_message(info), 2)
    img = Image(height=H, width=W, encoding='16UC1', step=2 * W)
    img.header.frame_id = 'camera_depth_optical_frame'
    img.data = render(height, pitch, roll).tobytes()
    for k in range(80):
        w.write('/camera/depth/image_raw', serialize_message(img), 10 + k)
    del w


class FloorCalibration(unittest.TestCase):
    def run_case(self, pitch, roll):
        with tempfile.TemporaryDirectory() as d:
            make_bag(d + '/b', 0.19, pitch, roll)
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                rc = C.main(d + '/b')
        text = out.getvalue()
        self.assertEqual(rc, 0, text)
        got = [float(re.search(key + r':=(-?[0-9.]+)', text).group(1)) for key in ('camera_z', 'camera_pitch', 'camera_roll')]
        self.assertAlmostEqual(got[0], 0.19, delta=0.004, msg=text)
        self.assertAlmostEqual(got[1], pitch, delta=0.004, msg=text)
        self.assertAlmostEqual(got[2], roll, delta=0.004, msg=text)

    def test_level(self):
        self.run_case(0.0, 0.0)

    def test_pitch_and_positive_roll(self):
        self.run_case(0.04, 0.03)

    def test_negative_roll(self):
        self.run_case(0.03, -0.03)


if __name__ == '__main__':
    unittest.main()
