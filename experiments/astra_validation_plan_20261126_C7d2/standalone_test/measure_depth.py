"""Depth 단독 시험의 읽기 전용 구독과 수신 정체 감시."""
import csv
import json
import math
import sys
import time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import Image, CameraInfo, PointCloud2
from tf2_msgs.msg import TFMessage

out = Path(sys.argv[1]); duration = float(sys.argv[2])
rclpy.init(); node = rclpy.create_node('astra_depth_locked_observer')
start = time.monotonic(); last = {}; counts = {}; info = {}; rows = []
def receive(topic, msg):
    now = time.monotonic(); last[topic] = now; counts[topic] = counts.get(topic, 0) + 1
    stamp = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
    extra = ''
    if topic == 'depth':
        info['image'] = {'width': msg.width, 'height': msg.height, 'encoding': msg.encoding, 'step': msg.step, 'frame': msg.header.frame_id}
        if counts[topic] % 15 == 1 and msg.encoding in ('16UC1', 'mono16'):
            raw = np.frombuffer(msg.data, dtype='>u2' if msg.is_bigendian else '<u2').reshape(msg.height, msg.step // 2)[:, :msg.width]
            extra = json.dumps({'sample_pixels': int(raw.size), 'zero': int(np.count_nonzero(raw == 0)), 'saturated': int(np.count_nonzero(raw == 65535))})
    if topic == 'points' and counts[topic] == 1:
        info['points'] = {'width': msg.width, 'height': msg.height, 'frame': msg.header.frame_id, 'point_step': msg.point_step, 'fields': [x.name for x in msg.fields]}
    if topic == 'info' and counts[topic] == 1:
        info['camera_info'] = {'width': msg.width, 'height': msg.height, 'frame': msg.header.frame_id, 'k': list(msg.k)}
    rows.append([topic, time.time_ns(), stamp, time.monotonic_ns(), extra])
node.create_subscription(Image, '/camera/depth/image_raw', lambda m: receive('depth', m), qos_profile_sensor_data)
node.create_subscription(CameraInfo, '/camera/depth/camera_info', lambda m: receive('info', m), qos_profile_sensor_data)
node.create_subscription(PointCloud2, '/camera/depth/points', lambda m: receive('points', m), qos_profile_sensor_data)
def tf_cb(msg):
    counts['tf_static'] = counts.get('tf_static', 0) + len(msg.transforms)
    info['tf_static'] = [{'parent': t.header.frame_id, 'child': t.child_frame_id} for t in msg.transforms]
node.create_subscription(TFMessage, '/tf_static', tf_cb, QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
reason = 'completed'
try:
    while time.monotonic() - start < duration and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
        elapsed = time.monotonic() - start
        if elapsed > 30 and any(k not in last or time.monotonic() - last[k] > 5 for k in ('depth', 'info', 'points')):
            reason = 'sensor_missing_or_stale'; break
        if 'image' in info and (info['image']['width'], info['image']['height']) != (640, 400):
            reason = 'unexpected_depth_size'; break
finally:
    with (out/'samples.csv').open('w', newline='') as f:
        writer = csv.writer(f); writer.writerow(['topic', 'recv_ros_ns', 'stamp_ns', 'steady_ns', 'extra']); writer.writerows(rows)
    (out/'observer.json').write_text(json.dumps({'reason': reason, 'counts': counts, 'info': info}, indent=2))
    node.destroy_node(); rclpy.shutdown()
sys.exit(0 if reason == 'completed' else 2)
