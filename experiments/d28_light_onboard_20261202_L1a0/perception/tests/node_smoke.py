#!/usr/bin/env python3
"""[Claude-05] 격리 netns: 실차 Depth 프레임을 지금 시각으로 30 Hz 재생해 경량 노드의 발행률·상태·CPU를 잰다(노트북). 끝에 입력을 끊어
DEPTH_STALE을 확인한다. 장착 TF는 offline_compare의 후보 값."""
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster

sys.path.insert(0, str(Path(__file__).resolve().parent))
from offline_compare import mount, read  # noqa: E402

HERE = Path(__file__).resolve().parents[1]
OUT = Path(os.environ['D5_OUT'])


def cpu_seconds(pid):
    f = Path('/proc/%d/stat' % pid).read_text().rsplit(')', 1)[1].split()
    return (int(f[11]) + int(f[12])) / os.sysconf('SC_CLK_TCK')


info, tfs, frames = read(Path(sys.argv[1]))
rclpy.init()
node = rclpy.create_node('depth_smoke')
tr, _ = mount(tfs)
t = TransformStamped(transform=tr)
t.header.frame_id, t.child_frame_id = 'base_footprint', frames[0].header.frame_id
StaticTransformBroadcaster(node).sendTransform(t)
image_pub = node.create_publisher(Image, '/camera/depth/image_raw', qos_profile_sensor_data)
info_pub = node.create_publisher(CameraInfo, '/camera/depth/camera_info', qos_profile_sensor_data)
got, states = [], []
node.create_subscription(PointCloud2, '/depth_obstacles/points', lambda m: got.append((time.monotonic(), m.width, m.header.frame_id)), 5)
node.create_subscription(String, '/auto_mapping/depth_status', lambda m: states.append((time.monotonic(), json.loads(m.data)['code'])), 10)
log = (OUT / 'node.log').open('w')
proc = subprocess.Popen([sys.executable, '-s', '-B', '-m', 'light_depth.node'], cwd=HERE, stdout=log, stderr=subprocess.STDOUT)


def feed(seconds, publish=True):
    start, n = time.monotonic(), 0
    while time.monotonic() - start < seconds:
        if publish and time.monotonic() - start >= n / 30:
            m = frames[n % len(frames)]
            m.header.stamp = info.header.stamp = node.get_clock().now().to_msg()
            info_pub.publish(info)
            image_pub.publish(m)
            n += 1
        rclpy.spin_once(node, timeout_sec=0.005)
    return n


try:
    feed(5)
    got.clear()
    c0, w0 = cpu_seconds(proc.pid), time.monotonic()
    sent = feed(20)
    c1, w1 = cpu_seconds(proc.pid), time.monotonic()
    times = [g[0] for g in got]
    gaps = sorted(b - a for a, b in zip(times, times[1:]))
    ready = [c for w, c in states if w0 <= w <= w1]
    cut = time.monotonic()
    feed(2, publish=False)
    after = [(round(w - cut, 2), c) for w, c in states if w > cut and c != 'DEPTH_READY']
    result = {'input_hz': round(sent / (w1 - w0), 2), 'output_hz': round(len(got) / (w1 - w0), 2),
              'gap_median_s': round(gaps[len(gaps) // 2], 3) if gaps else None, 'gap_max_s': round(gaps[-1], 3) if gaps else None,
              'frames_out': sorted({g[2] for g in got}), 'node_cpu_core_%': round(100 * (c1 - c0) / (w1 - w0), 1),
              'status_codes': {c: ready.count(c) for c in set(ready)}, 'first_non_ready_after_cut': after[:1],
              'outputs_after_cut_s': round(max((g[0] for g in got), default=cut) - cut, 2)}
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
