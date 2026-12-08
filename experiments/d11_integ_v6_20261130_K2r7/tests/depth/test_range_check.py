"""[Depth 거리 점검 도구 시험] 알려진 값의 합성 기록을 만들어 도구가 같은 값을 읽는지, 부족하면 INCONCLUSIVE인지 본다(ROS source 필요)."""
import contextlib
import io
import math
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
import rosbag2_py
from geometry_msgs.msg import TransformStamped
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Image, LaserScan
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'integ/field'))
import depth_range_check as C  # noqa: E402


def make_bag(path, depth_mm=910, lidar_m=0.98, frames=12, yaw=math.pi, tf=True):
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    for name, kind in (('/camera/depth/image_raw', 'sensor_msgs/msg/Image'), ('/scan', 'sensor_msgs/msg/LaserScan'),
                       ('/tf_static', 'tf2_msgs/msg/TFMessage')):
        w.create_topic(rosbag2_py.TopicMetadata(name=name, type=kind, serialization_format='cdr'))
    if tf:
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = 'base_link', 'laser_link'
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        w.write('/tf_static', serialize_message(TFMessage(transforms=[t])), 1)
    for k in range(frames):
        img = Image(height=400, width=640, encoding='16UC1', step=1280)
        img.data = np.full((400, 640), depth_mm, '<u2').tobytes()
        w.write('/camera/depth/image_raw', serialize_message(img), 10 + 2 * k)
        s = LaserScan(angle_min=-math.pi, angle_max=math.pi, angle_increment=math.radians(1), range_min=0.1, range_max=10.0)
        s.header.frame_id = 'laser_link'
        # laser_link가 180° 돌아 있으므로 로봇 정면은 스캔 각 ±180° 쪽이다. 다른 방향에는 다른 거리를 넣는다.
        s.ranges = [lidar_m if abs(math.degrees(math.atan2(math.sin(-math.pi + i * s.angle_increment + yaw),
                                                           math.cos(-math.pi + i * s.angle_increment + yaw)))) <= 5 else 3.0
                    for i in range(361)]
        w.write('/scan', serialize_message(s), 11 + 2 * k)
    del w


def run(argv):
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        rc = C.main(argv)
    return rc, out.getvalue()


class RangeCheck(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.d = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def test_known_values(self):
        make_bag(str(self.d / 'a'))
        rc, text = run([str(self.d / 'a'), '--truth', '1.0', '--lidar-truth', '0.98'])
        self.assertEqual(rc, 0, text)
        self.assertIn('ratio 0.910', text)
        self.assertIn('ratio 1.000', text)

    def test_too_few_frames_and_missing_tf(self):
        make_bag(str(self.d / 'few'), frames=3)
        self.assertEqual(run([str(self.d / 'few'), '--truth', '1.0'])[0], 3)
        make_bag(str(self.d / 'notf'), tf=False)
        self.assertEqual(run([str(self.d / 'notf'), '--truth', '1.0'])[0], 3)

    def test_empty_depth_is_inconclusive(self):
        make_bag(str(self.d / 'zero'), depth_mm=0)
        rc, text = run([str(self.d / 'zero'), '--truth', '1.0'])
        self.assertEqual(rc, 3, text)
        self.assertNotIn('MEASURED', text)


if __name__ == '__main__':
    unittest.main()
