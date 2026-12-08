"""[TF 정합 점검] 격리 netns에서 URDF(robot_state_publisher)와 Edge launch가 쓰는 정적 TF를 함께 띄워, 자식 프레임별 부모·값과
바닥 기준 높이를 센다. 인자: <base_footprint_z> <camera_z> <camera_pitch>. 실차 드라이버(astra)의 TF는 포함하지 않는다."""
import math
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_msgs.msg import TFMessage

bz, cz, cp = (float(v) for v in sys.argv[1:4])
stp = lambda name, a: ['ros2', 'run', 'tf2_ros', 'static_transform_publisher', *a, '--ros-args', '-r', '__node:=' + name]
procs = [subprocess.Popen(c, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True) for c in (
    ['ros2', 'launch', 'limo_description', 'load_urdf.launch.py'],
    stp('static_tf_base_footprint_to_base_link', ['--x', '0', '--y', '0', '--z', str(bz), '--yaw', '0', '--pitch', '0', '--roll', '0',
                                                  '--frame-id', 'base_footprint', '--child-frame-id', 'base_link']),
    stp('static_tf_base_to_camera', ['--x', '0.084', '--y', '0.0', '--z', str(cz), '--roll', '0', '--pitch', str(cp), '--yaw', '0',
                                     '--frame-id', 'base_link', '--child-frame-id', 'camera_link']))]
rclpy.init()
node = rclpy.create_node('tf_tree_probe')
seen = {}


def got(msg, kind):
    for t in msg.transforms:
        v, q = t.transform.translation, t.transform.rotation
        seen.setdefault(t.child_frame_id, set()).add((kind, t.header.frame_id) + tuple(round(a, 4) for a in (v.x, v.y, v.z, q.x, q.y, q.z, q.w)))


node.create_subscription(TFMessage, '/tf_static', lambda m: got(m, 'static'),
                         QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
node.create_subscription(TFMessage, '/tf', lambda m: got(m, 'dynamic'), 100)
end = time.monotonic() + 12
while time.monotonic() < end:
    rclpy.spin_once(node, timeout_sec=0.1)
static_pubs = sorted(p.node_name for p in node.get_publishers_info_by_topic('/tf_static'))
for p in procs:
    import os, signal
    try:
        os.killpg(p.pid, signal.SIGINT)
        p.wait(8)
    except Exception:
        os.killpg(p.pid, signal.SIGKILL)
print('args base_z=%.3f camera_z=%.3f pitch=%.3f' % (bz, cz, cp))
print('tf_static publishers:', static_pubs)
dup = {c: v for c, v in seen.items() if len({(x[1],) + x[2:] for x in v}) > 1}
for c in sorted(seen):
    for x in sorted(seen[c]):
        print('  %-24s <- %-16s %-7s xyz=(%.4f %.4f %.4f)' % (c, x[1], x[0], *x[2:5]))
print('children with more than one parent/value:', sorted(dup) or 'none')


def mat(x):
    px, py, pz, qx, qy, qz, qw = x[2:]
    m = np.eye(4)
    m[:3, :3] = [[1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
                 [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
                 [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]]
    m[:3, 3] = [px, py, pz]
    return m


missing = [f for f in ('base_link', 'laser_link', 'imu_link', 'camera_link') if f not in seen]
for f in ('base_link', 'laser_link', 'imu_link', 'camera_link'):
    if f in missing:
        continue
    m, c = np.eye(4), f
    while c != 'base_footprint' and c in seen:
        x = sorted(seen[c])[0]
        m, c = mat(x) @ m, x[1]
    print('height_above_base_footprint %-12s %.4f m (root %s)' % (f, m[2, 3], c))
node.destroy_node()
rclpy.shutdown()
print('RESULT', 'UNCERTAIN missing %s' % missing if missing else 'MEASURED')
