"""[12-01 후보] unverified_tap의 datagram을 받아 rosbag2에 '/unverified/…' 토픽으로만 기록한다. ROS 노드·발행 없음.
사용: unverified_recorder.py <unix socket 경로(새로)> <새 bag 폴더> [--seconds N]. SIGINT로 끝낸다. 아무것도 덮어쓰지 않는다."""
import json
import os
import signal
import socket
import sys
import time

import rosbag2_py

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from unverified_tap import MAX_DATAGRAM, unpack      # noqa: E402

TYPES = {'/scan': 'sensor_msgs/msg/LaserScan', '/odom_nav2': 'nav_msgs/msg/Odometry', '/odom': 'nav_msgs/msg/Odometry',
         '/imu': 'sensor_msgs/msg/Imu', '/camera/depth/ldc': 'sensor_msgs/msg/CompressedImage',
         '/camera/depth/camera_info': 'sensor_msgs/msg/CameraInfo', '/tf': 'tf2_msgs/msg/TFMessage',
         '/tf_static': 'tf2_msgs/msg/TFMessage'}


def main():
    sock_path, bag = sys.argv[1], sys.argv[2]
    limit = float(sys.argv[4]) if len(sys.argv) > 4 and sys.argv[3] == '--seconds' else None
    if os.path.exists(bag) or os.path.exists(sock_path):
        sys.exit('이미 있음(덮어쓰지 않음)')
    s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    old = os.umask(0o077)
    s.bind(sock_path)
    os.umask(old)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 * 1024 * 1024)
    s.settimeout(0.2)
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    made, counts, gate_last = set(), {}, None
    # [r2] gate 필드는 **시계 관문**만이다. gate=1이어도 센서 관문(StagingGuard)이 버린 표본이 섞일 수 있으므로 이 bag은 전부 미검증이다.
    w.create_topic(rosbag2_py.TopicMetadata(name='/unverified/gate_state', type='std_msgs/msg/String', serialization_format='cdr'))
    stop = []
    signal.signal(signal.SIGINT, lambda *a: stop.append(1))
    signal.signal(signal.SIGTERM, lambda *a: stop.append(1))
    from rclpy.serialization import serialize_message
    from std_msgs.msg import String
    end = None if limit is None else time.monotonic() + limit
    while not stop and (end is None or time.monotonic() < end):
        try:
            blob = s.recv(MAX_DATAGRAM + 1024)
        except socket.timeout:
            continue
        except InterruptedError:
            continue
        try:
            topic, data, gate, reason, rx = unpack(blob)
        except (ValueError, UnicodeDecodeError):
            counts['bad'] = counts.get('bad', 0) + 1
            continue
        if topic not in TYPES:
            counts['unknown_topic'] = counts.get('unknown_topic', 0) + 1
            continue
        name = '/unverified' + topic
        if name not in made:
            w.create_topic(rosbag2_py.TopicMetadata(name=name, type=TYPES[topic], serialization_format='cdr'))
            made.add(name)
        if (gate, reason) != gate_last:                # 관문 상태가 바뀔 때만 남긴다
            gate_last = (gate, reason)
            w.write('/unverified/gate_state', serialize_message(String(data=json.dumps({'gate': gate, 'reason': reason, 'rx_ns': rx}))), rx)
        try:
            w.write(name, data, rx)
        except Exception as exc:               # [r2] 디스크 가득 등: 세고 알린 뒤 계속(다른 프로세스에 영향 없음)
            counts['write_error'] = counts.get('write_error', 0) + 1
            if counts['write_error'] == 1:
                print('UNVERIFIED_WRITE_ERROR %s' % type(exc).__name__, flush=True)
            continue
        counts[name] = counts.get(name, 0) + 1
    del w
    s.close()
    print('UNVERIFIED_RECORD ' + json.dumps(counts), flush=True)


if __name__ == '__main__':
    main()
