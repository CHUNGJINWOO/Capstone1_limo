"""기록 전용 tap·기록기: 기록기 부재·정체 때 비차단, 오류 비전파, 원본 바이트 보존, '/unverified' 토픽만, ROS 발행 없음. ROS 그래프 불필요."""
import json
import os
import signal
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

CAND = Path(__file__).resolve().parents[1] / 'candidate' / 'edge_link'
sys.path.insert(0, str(CAND))
from unverified_tap import Tap, pack, unpack          # noqa: E402


def short_dir():
    """AF_UNIX 경로 한도(108자) 때문에 짧은 사용자 전용 폴더를 쓴다. 지우지 않는다(로그아웃 때 사라진다)."""
    return tempfile.mkdtemp(prefix='uvt-', dir='/run/user/%d' % os.getuid())


class TapTest(unittest.TestCase):
    def test_disabled_does_nothing(self):
        t = Tap('')
        t.send('/scan', b'x', True, '')
        self.assertEqual(sum(t.counts.values()), 0)

    def test_no_receiver_drops_without_error(self):
        t = Tap(short_dir() + '/absent')
        t.send('/scan', b'x' * 100, False, 'CLOCK')
        self.assertEqual(t.counts['dropped'], 1)

    def test_stalled_receiver_never_blocks(self):
        if True:
            d = short_dir()
            r = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
            r.bind(d + '/s')
            t = Tap(d + '/s')
            worst = 0.0
            for _ in range(3000):                    # 아무도 읽지 않는다
                a = time.perf_counter(); t.send('/camera/depth/ldc', b'd' * 55000, False, 'R'); worst = max(worst, time.perf_counter() - a)
            r.close()
        self.assertGreater(t.counts['dropped'], 0)
        self.assertLess(worst, 0.05, 'send가 %.3f s 걸림' % worst)

    def test_oversize_counted_and_errors_swallowed(self):
        t = Tap(short_dir() + '/s')
        t.send('/x', b'0' * 300000, True, '')
        self.assertEqual(t.counts['oversize'], 1)
        t.send(None, b'1', True, '')                 # 잘못된 인자
        self.assertEqual(t.counts['error'], 1)

    def test_shared_or_long_directory_disables(self):
        d = short_dir(); os.chmod(d, 0o755)
        t = Tap(d + '/s'); t.send('/scan', b'x', True, '')
        self.assertEqual((t.status()['disabled'], t.counts['sent']), ('DIRECTORY_NOT_PRIVATE', 0))
        os.chmod(d, 0o700)
        self.assertEqual(Tap(d + '/' + 'x' * 120).status()['disabled'], 'PATH_TOO_LONG')

    def test_pack_roundtrip(self):
        self.assertEqual(unpack(pack('/scan', b'abc', 0, 'why', 5)), ('/scan', b'abc', 0, 'why', 5))

    def test_record_end_to_end_bytes_identical_and_only_unverified(self):
        from rclpy.serialization import serialize_message
        from sensor_msgs.msg import CompressedImage, LaserScan
        if True:
            d = short_dir()
            p = subprocess.Popen([sys.executable, '-s', '-B', str(CAND / 'unverified_recorder.py'), d + '/s', d + '/bag'], stdout=subprocess.PIPE, text=True)
            for _ in range(200):
                if os.path.exists(d + '/s'):
                    break
                time.sleep(0.02)
            self.assertEqual(os.stat(d + '/s').st_mode & 0o077, 0)
            t = Tap(d + '/s')
            sent = []
            for i in range(60):
                m = LaserScan(); m.header.stamp.sec = i; m.ranges = [1.0] * 244
                c = CompressedImage(format='16UC1; ldc1 zstd3', data=bytes(55000))
                for topic, blob in (('/scan', serialize_message(m)), ('/camera/depth/ldc', serialize_message(c))):
                    t.send(topic, blob, i > 30, 'CLOCK_OFFSET_EXCEEDS_LIMIT' if i <= 30 else '')
                    sent.append(('/unverified' + topic, bytes(blob)))
                time.sleep(0.005)
            t.send('/cmd_vel', b'zz', True, '')       # 목록에 없는 토픽은 기록하지 않는다
            time.sleep(0.5)
            p.send_signal(signal.SIGINT)
            out = p.communicate(timeout=20)[0]
            import rosbag2_py
            r = rosbag2_py.SequentialReader()
            r.open(rosbag2_py.StorageOptions(uri=d + '/bag', storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
            got, gates = [], []
            while r.has_next():
                n, data, ts = r.read_next()
                self.assertTrue(n.startswith('/unverified/'), n)
                (gates if n == '/unverified/gate_state' else got).append((n, bytes(data)))
        self.assertEqual(t.counts['dropped'], 0, t.counts)
        self.assertEqual(sorted(got), sorted(sent))
        self.assertEqual(len(gates), 2, out)
        self.assertIn('unknown_topic', out)

    def test_recorder_has_no_ros_node_or_publisher(self):
        src = (CAND / 'unverified_recorder.py').read_text()
        for word in ('create_node', 'create_publisher', 'rclpy.init', 'Node('):
            self.assertNotIn(word, src)


if __name__ == '__main__':
    unittest.main()
