"""bag_compare.py 시험: 합성 rosbag 두 개(rosbag2_py로 직접 씀, DDS 없음)로 압축 비교·지연·손실·전송량 계산을 확인한다.
실행(ROS source 뒤): python3 -s -B tests/test_bag_compare.py"""
import json
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'tools'))
import bag_compare as BC                                              # noqa: E402
sys.path.insert(0, str(BC.CODEC_DIR))
import depthcodec                                                     # noqa: E402

T0 = 1_795_900_000_000_000_000
MS = 1_000_000


def write_bag(path, rows):
    import rosbag2_py
    from rclpy.serialization import serialize_message
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    made = set()
    for topic, typ, msg, t in rows:
        if topic not in made:
            w.create_topic(rosbag2_py.TopicMetadata(name=topic, type=typ, serialization_format='cdr'))
            made.add(topic)
        w.write(topic, serialize_message(msg), t)
    del w


def stamp(msg, ns):
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 1_000_000_000)
    return msg


class BagCompare(unittest.TestCase):
    def test_compression_and_link_stats(self):
        import numpy as np
        from sensor_msgs.msg import CompressedImage, Image, LaserScan
        d = Path(tempfile.mkdtemp(prefix='bagcmp-'))
        edge, central = [], []
        for i in range(5):
            ns = T0 + i * 66 * MS
            px = (np.arange(64 * 48, dtype=np.uint16) * (i + 1)).astype('<u2').tobytes()
            raw = stamp(Image(encoding='16UC1', width=64, height=48, step=128, is_bigendian=0, data=px), ns)
            blob = depthcodec.encode(depthcodec.DepthImage('16UC1', 64, 48, 128, 0, px), 'zstd3')
            if i == 4:
                blob = blob[:-3] + b'xyz'                                # 손상 프레임: 복원 실패로 세야 한다
            ldc = stamp(CompressedImage(format='ldc1', data=blob), ns)
            edge += [('/camera/depth/image_raw', 'sensor_msgs/msg/Image', raw, ns + 1 * MS),
                     ('/camera/depth/ldc', 'sensor_msgs/msg/CompressedImage', ldc, ns + 2 * MS)]
        for i in range(10):
            ns = T0 + i * 100 * MS
            scan = stamp(LaserScan(ranges=[1.0] * 244), ns)
            edge.append(('/scan', 'sensor_msgs/msg/LaserScan', scan, ns + 1 * MS))
            if i != 7:                                                  # 1개 손실
                central.append(('/scan', 'sensor_msgs/msg/LaserScan', scan, ns + 25 * MS + i * MS))   # 지연 25 + i ms
        write_bag(d / 'edge', edge)
        write_bag(d / 'central', central)
        out = d / 'r.json'
        BC.main(['--edge', str(d / 'edge'), '--central', str(d / 'central'), '--out', str(out), '--map', '/scan=/scan',
                 '--clock-offset-ns', str(5 * MS), '--clock-uncertainty-ns', str(2 * MS)])
        r = json.loads(out.read_text())
        c = r['compression']
        self.assertEqual((c['ldc_frames'], c['decoded'], c['decode_errors'], c['paired'], c['pixel_equal'], c['pixel_mismatch']),
                         (5, 4, 1, 4, 4, 0))
        self.assertGreater(c['ratio_mean'], 1.0)
        s = r['link']['/scan']
        self.assertEqual((s['edge_count'], s['central_count'], s['central_matched_stamps']), (10, 9, 9))
        self.assertAlmostEqual(s['loss_ratio'], 0.1)
        self.assertEqual(s['latency_ms']['clock'], 'corrected')
        self.assertAlmostEqual(s['latency_ms']['p50'], 20 + 4, delta=1.01)    # 25+i−5(offset), i 중앙값 근처
        self.assertEqual(s['latency_ms']['uncertainty_ms'], 2.0)
        self.assertIsNotNone(s['central_interarrival_ms']['jitter_std'])
        self.assertGreater(s['edge_bytes_per_s'], 0)
        with self.assertRaises(SystemExit):                              # 결과 덮어쓰기 금지
            BC.main(['--edge', str(d / 'edge'), '--out', str(out)])


if __name__ == '__main__':
    unittest.main(verbosity=2)
