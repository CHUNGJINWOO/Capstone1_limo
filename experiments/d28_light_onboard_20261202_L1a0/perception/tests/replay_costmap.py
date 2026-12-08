#!/usr/bin/env python3
"""[Claude-05 12-02] smoke05의 **같은 궤적**을 실제 Nav2 costmap 노드에 다시 넣어 지우기 정책만 바꿔 비교한다(계획기·로봇 없음, 격리 netns).
센서는 Claude-03의 tests/mock_world.py 계산(읽기 전용)과 light_depth.core로 만든다. 사용: replay_costmap.py <variant> <world.csv> <출력 폴더>"""
import copy
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Transform, TransformStamped
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

P = Path(__file__).resolve().parents[1]
D28 = P.parent
sys.path[:0] = [str(D28 / 'tests'), str(P)]
import mock_world as M  # noqa: E402
from light_depth.core import Projector, Settings, depth_to_metres  # noqa: E402

BOX = (1.9, 1.5, 2.15, 1.75)
VARIANTS = ('current', 'minrange055', 'voxel', 'noclear')


def local_params(variant):
    p = copy.deepcopy(yaml.safe_load((D28 / 'config/nav2_light.yaml').read_text())['local_costmap']['local_costmap']['ros__parameters'])
    p.update(use_sim_time=False, publish_frequency=5.0)
    layer = p['depth_layer']
    # 통합 설정이 이미 바뀌었어도 'current'는 00:58의 원인 상태(최소 거리 0)를 재현한다.
    layer['depth_clear']['raytrace_min_range'] = 0.55 if variant == 'minrange055' else 0.0
    if variant == 'noclear':
        layer['observation_sources'] = 'depth_mark'
    if variant == 'voxel':
        layer.update(plugin='nav2_costmap_2d::VoxelLayer', origin_z=0.0, z_resolution=0.025, z_voxels=16, mark_threshold=0,
                     unknown_threshold=16, publish_voxel_map=False)
    return p


class Fake(M.World):  # 모의의 영상·스캔 계산만 쓴다(Node 초기화 안 함)
    def __init__(self, sink, clock):
        self.x, self.y, self.th = 1.0, 1.0, 0.3
        self.rng = np.random.default_rng(3)
        self.sink, self.clock_ = sink, clock
        self.info_pub = self.Pub(sink, 'info')
        self.img_pub = self.Pub(sink, 'img')
        self.scan_pub = self.Pub(sink, 'scan')

    class Pub:
        def __init__(self, sink, key):
            self.sink, self.key = sink, key

        def publish(self, m):
            self.sink[self.key] = m

    def dropped(self, name):
        return False

    def get_clock(self):
        return self.clock_


def mount():
    r = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
    c, s = math.cos(M.PITCH), math.sin(M.PITCH)
    m = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]) @ r
    w = math.sqrt(max(0.0, 1 + np.trace(m))) / 2
    tr = Transform()
    tr.translation.x, tr.translation.z = M.CAM_X, M.CAM_Z
    tr.rotation.w = w
    tr.rotation.x, tr.rotation.y, tr.rotation.z = (m[2, 1] - m[1, 2]) / (4 * w), (m[0, 2] - m[2, 0]) / (4 * w), (m[1, 0] - m[0, 1]) / (4 * w)
    return tr


def main():
    variant, world_csv, out = sys.argv[1], Path(sys.argv[2]), Path(sys.argv[3])
    assert variant in VARIANTS
    rows = [r.split(',') for r in world_csv.read_text().splitlines() if r]
    hit = next((float(r[0]) for r in rows if r[1] == 'LOW_COLLISION'), None)
    poses = [(float(r[0]), float(r[2]), float(r[3]), float(r[4])) for r in rows if r[1] == 'POSE']
    first_move = next(t for t, x, y, _ in poses if math.hypot(x - poses[0][1], y - poses[0][2]) > 0.01)
    poses = [p for p in poses if first_move - 4.0 <= p[0] <= (hit or poses[-1][0])]
    params = out / ('params_%s.yaml' % variant)
    params.write_text(yaml.safe_dump({'costmap': {'costmap': {'ros__parameters': local_params(variant)}}}))
    rclpy.init()
    node = rclpy.create_node('d5_replay')
    log = (out / ('costmap_%s.log' % variant)).open('w')
    proc = subprocess.Popen(['/opt/ros/humble/lib/nav2_costmap_2d/nav2_costmap_2d', '--ros-args', '--params-file', str(params)],
                            stdout=log, stderr=subprocess.STDOUT)
    grids = []
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OccupancyGrid, '/costmap/costmap', lambda m: grids.append(m), latched)
    try:
        static, dynamic = StaticTransformBroadcaster(node), TransformBroadcaster(node)
        fixed = []
        for child, x, z in (('laser_link', M.LASER_X, 0.126), ('camera_link', M.CAM_X, M.CAM_Z)):
            t = TransformStamped()
            t.header.stamp = node.get_clock().now().to_msg()
            t.header.frame_id, t.child_frame_id = 'base_footprint', child
            t.transform.translation.x, t.transform.translation.z = x, z
            fixed.append(t)
        static.sendTransform(fixed)
        scan_pub = node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        mark = node.create_publisher(PointCloud2, '/depth_obstacles/points', 5)
        clear = node.create_publisher(PointCloud2, '/depth_obstacles/clearing_points', 5)
        sink = {}
        fake = Fake(sink, node.get_clock())
        projector = None

        def send(pose):
            nonlocal projector
            fake.x, fake.y, fake.th = pose[1:]
            stamp = node.get_clock().now().to_msg()
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, 'odom', 'base_footprint'
            t.transform.translation.x, t.transform.translation.y = fake.x, fake.y
            t.transform.rotation.z, t.transform.rotation.w = math.sin(fake.th / 2), math.cos(fake.th / 2)
            dynamic.sendTransform(t)
            fake.scan()
            fake.depth()
            m = sink['img']
            projector = projector or Projector(list(sink['info'].k), m.width, m.height, mount(), Settings())
            obs, ground, _ = projector.process(depth_to_metres(bytes(m.data), m.width, m.height, m.step, m.encoding, False))
            sink['scan'].header.stamp = stamp
            scan_pub.publish(sink['scan'])
            h = Header(stamp=stamp, frame_id='base_footprint')
            mark.publish(point_cloud2.create_cloud_xyz32(h, obs))
            clear.publish(point_cloud2.create_cloud_xyz32(h, ground))
            return int(((np.abs(obs[:, 0]) < 9)).sum()) if len(obs) else 0

        client = node.create_client(ChangeState, '/costmap/costmap/change_state')
        if not client.wait_for_service(timeout_sec=15):
            raise RuntimeError('NO_SERVICE')
        for transition in (1, 3):
            send(poses[0])
            request = ChangeState.Request()
            request.transition.id = transition
            future = client.call_async(request)
            end = time.monotonic() + 20
            while not future.done() and time.monotonic() < end:
                send(poses[0])
                rclpy.spin_once(node, timeout_sec=0.05)
            if not future.done() or not future.result().success:
                raise RuntimeError('LIFECYCLE_%d' % transition)
        series = []
        start = time.monotonic()
        base = poses[0][0]
        for pose in poses:
            while time.monotonic() - start < pose[0] - base:
                rclpy.spin_once(node, timeout_sec=0.01)
            send(pose)
            rclpy.spin_once(node, timeout_sec=0.01)
            if grids:
                g = grids[-1]
                res, ox, oy = g.info.resolution, g.info.origin.position.x, g.info.origin.position.y
                data = np.array(g.data).reshape(g.info.height, g.info.width)
                j, i = np.nonzero(data == 100)
                x, y = ox + (i + 0.5) * res, oy + (j + 0.5) * res
                inbox = (x > BOX[0] - 0.05) & (x < BOX[2] + 0.05) & (y > BOX[1] - 0.05) & (y < BOX[3] + 0.05)
                corner = inbox & (np.hypot(x - BOX[0], y - BOX[3]) < 0.10)
                d = float(np.hypot(x[inbox] - pose[1], y[inbox] - pose[2]).min()) if inbox.any() else None
                true = math.hypot(max(BOX[0] - pose[1], 0, pose[1] - BOX[2]), max(BOX[1] - pose[2], 0, pose[2] - BOX[3]))
                series.append({'t': round(pose[0] - base, 2), 'true_dist': round(true, 3), 'box_cells': int(inbox.sum()),
                               'corner_cells': int(corner.sum()), 'lethal_dist': None if d is None else round(d, 3)})
        (out / ('series_%s.json' % variant)).write_text(json.dumps(series))
        near = [s for s in series if s['true_dist'] < 0.45]
        summary = {'variant': variant, 'samples': len(series), 'max_box_cells': max(s['box_cells'] for s in series),
                   'near_samples': len(near), 'near_box_cells_min_max': [min(s['box_cells'] for s in near), max(s['box_cells'] for s in near)] if near else None,
                   'near_corner_cells_min_max': [min(s['corner_cells'] for s in near), max(s['corner_cells'] for s in near)] if near else None,
                   'at_end': series[-1]}
        (out / ('summary_%s.json' % variant)).write_text(json.dumps(summary))
        print(json.dumps(summary))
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


if __name__ == '__main__':
    main()
