#!/usr/bin/env python3
"""[Claude-05] 격리 netns: 낙하 노드 실행 시험. 영상 없음 → 정상 바닥(실차 장) → 낙하 삽입 장 → 정상 → 영상 끊김.
publish_estop:=true 로 띄워 /safety/estop이 stop 동안에만 true인지도 본다."""
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, String
from tf2_ros import StaticTransformBroadcaster

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE)]
from cliff_scenarios import Camera  # noqa: E402
from light_depth.core import depth_to_metres  # noqa: E402
from offline_compare import mount, read  # noqa: E402

OUT = Path(os.environ['D5_OUT'])
info, tfs, frames = read(Path(sys.argv[1]))
tr, _ = mount(tfs)
cam = Camera(info.k, info.width, info.height, tr)
t_low = cam.plane(-0.15)[0]
t0, x, y = cam.plane(0.0)
with np.errstate(invalid='ignore'):
    region = np.isfinite(t0) & (x >= 0.70)
good = frames[:20]
bad = []
for m in good:
    d = depth_to_metres(m.data, m.width, m.height, m.step, m.encoding)
    raw = np.where(region, np.clip(np.where(np.isfinite(t_low), t_low, 0) * 1000, 0, 65535), d * 1000).astype(np.uint16)
    n = Image(height=m.height, width=m.width, encoding='16UC1', step=m.width * 2, data=raw.tobytes())
    n.header.frame_id = m.header.frame_id
    bad.append(n)
rclpy.init()
node = rclpy.create_node('cliff_smoke')
t = TransformStamped(transform=tr)
t.header.frame_id, t.child_frame_id = 'base_footprint', frames[0].header.frame_id
StaticTransformBroadcaster(node).sendTransform(t)
image_pub = node.create_publisher(Image, '/camera/depth/image_raw', qos_profile_sensor_data)
info_pub = node.create_publisher(CameraInfo, '/camera/depth/camera_info', qos_profile_sensor_data)
states, stops, estops = [], [], []
node.create_subscription(String, '/cliff/status', lambda m: states.append((time.monotonic(), json.loads(m.data))), 50)
node.create_subscription(Bool, '/cliff/stop', lambda m: stops.append((time.monotonic(), m.data)), 50)
node.create_subscription(Bool, '/safety/estop', lambda m: estops.append((time.monotonic(), m.data)), 50)
log = (OUT / 'node.log').open('w')
proc = subprocess.Popen([sys.executable, '-s', '-B', '-m', 'cliff.node', '--ros-args', '-p', 'publish_estop:=true'], cwd=HERE.parent,
                        stdout=log, stderr=subprocess.STDOUT)
phases = {}


def feed(name, seconds, source):
    start, n = time.monotonic(), 0
    while time.monotonic() - start < seconds:
        if source is not None and time.monotonic() - start >= n / 30:
            m = source[n % len(source)]
            m.header.stamp = info.header.stamp = node.get_clock().now().to_msg()
            info_pub.publish(info)
            image_pub.publish(m)
            n += 1
        rclpy.spin_once(node, timeout_sec=0.005)
    phases[name] = (start, time.monotonic())


try:
    feed('no_image', 3.0, None)
    feed('floor', 5.0, good)
    feed('drop', 3.0, bad)
    feed('floor_again', 3.0, good)
    feed('cut', 2.0, None)
    result = {}
    for name, (a, b) in phases.items():
        s = [(w - a, v) for w, v in states if a <= w < b]
        codes = [v['code'] for _, v in s]
        settled = [v['code'] for w, v in s if w > 1.0]
        first = {}
        for w, v in s:
            first.setdefault(v['code'], round(w, 2))
        inside = [v for w, v in estops if a + 1.0 <= w < b]
        result[name] = {'first_seen_s': first, 'settled_codes': {c: settled.count(c) for c in set(settled)},
                        'stop_true_after_1s': sorted({v for w, v in stops if a + 1.0 <= w < b}), 'estop_msgs_after_1s': len(inside),
                        'estop_false_sent': any(not v for v in inside)}
    (OUT / 'result.json').write_text(json.dumps(result, indent=1))
    print(json.dumps(result))
finally:
    proc.send_signal(2)
    try:
        proc.wait(10)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(5)
    log.close()
    node.destroy_node()
    rclpy.shutdown()
