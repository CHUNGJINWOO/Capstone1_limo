#!/usr/bin/env python3
"""[Claude-05 12-02] 지우기 정책 비교(실제 Humble costmap, 2D 모의 센서, 계획기 없음). Depth만 보는 장애물로:
① 0.9 m 앞 낮은 상자 보임 → ② 상자를 치움(그 자리 바닥이 보임) → ③ 1.0 m 높이 물체가 보임 → ④ 치움 → ⑤ 낮은 상자에 0.2 m까지 접근(사각).
각 단계 끝의 장애물 자리 치명 칸 수. 사용: ghost_costmap.py <variant> <출력 폴더>"""
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
import subprocess
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import replay_costmap as R  # noqa: E402
from replay_costmap import M, Projector, Settings, depth_to_metres  # noqa: E402

BOX = (1.9, 1.5, 2.15, 1.75)
VARIANTS = {'current': ('obstacle', 0.0, True), 'noclear': ('obstacle', 0.0, False), 'voxel': ('voxel', 0.0, True),
            'voxel_dense': ('voxel', 0.1, True), 'obstacle_dense': ('obstacle', 0.1, True), 'voxel_full': ('voxel', 0.1, True), 'split': ('split', 0.1, True)}


def split_params(params):
    """낮은 점(<0.12 m)은 Voxel 층(바닥 광선은 아래 칸만 지움), 높은 점은 2D 층(지금처럼 지움)으로 나눈다. 설정만의 변경."""
    base = params.pop('depth_layer')
    mark, clear = base['depth_mark'], base['depth_clear']
    params['depth_low_layer'] = dict(plugin='nav2_costmap_2d::VoxelLayer', enabled=True, origin_z=0.0, z_resolution=0.025,
                                     z_voxels=16, mark_threshold=0, unknown_threshold=16, publish_voxel_map=False,
                                     observation_sources='low_mark low_clear',
                                     low_mark=dict(mark, max_obstacle_height=0.12), low_clear=dict(clear))
    params['depth_high_layer'] = dict(plugin='nav2_costmap_2d::ObstacleLayer', enabled=True,
                                      observation_sources='high_mark high_clear',
                                      high_mark=dict(mark, min_obstacle_height=0.12), high_clear=dict(clear))
    params['plugins'] = ['scan_layer', 'depth_low_layer', 'depth_high_layer', 'inflation_layer']
    return params


def main():
    variant, out = sys.argv[1], Path(sys.argv[2])
    layer, step, clearing = VARIANTS[variant]
    params = R.local_params('voxel' if layer == 'voxel' else 'current')
    if layer == 'split':
        params = split_params(params)
    if not clearing:
        params['depth_layer']['observation_sources'] = 'depth_mark'
    path = out / ('params_%s.yaml' % variant)
    path.write_text(yaml.safe_dump({'costmap': {'costmap': {'ros__parameters': params}}}))
    rclpy.init()
    node = rclpy.create_node('d5_ghost')
    log = (out / ('costmap_%s.log' % variant)).open('w')
    proc = subprocess.Popen(['/opt/ros/humble/lib/nav2_costmap_2d/nav2_costmap_2d', '--ros-args', '--params-file', str(path)],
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
        fake = R.Fake(sink, node.get_clock())
        state = {'pose': (1.0, 1.62, 0.0)}
        projector = [None]
        low = list(M.LOW)
        counts = []

        def send():
            fake.x, fake.y, fake.th = state['pose']
            stamp = node.get_clock().now().to_msg()
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, 'odom', 'base_footprint'
            t.transform.translation.x, t.transform.translation.y = fake.x, fake.y
            t.transform.rotation.w = 1.0
            dynamic.sendTransform(t)
            fake.scan()
            fake.depth()
            m = sink['img']
            projector[0] = projector[0] or Projector(list(sink['info'].k), m.width, m.height, R.mount(), Settings(clear_range_step=step, clear_height_step=0.025 if variant in ('voxel_full', 'split') else 0.0))
            obs, ground, _ = projector[0].process(depth_to_metres(bytes(m.data), m.width, m.height, m.step, m.encoding, False))
            counts.append(len(ground))
            sink['scan'].header.stamp = stamp
            scan_pub.publish(sink['scan'])
            h = Header(stamp=stamp, frame_id='base_footprint')
            mark.publish(point_cloud2.create_cloud_xyz32(h, obs))
            clear.publish(point_cloud2.create_cloud_xyz32(h, ground))

        def run(seconds, move=None):
            begin = time.monotonic()
            while time.monotonic() - begin < seconds:
                if move:
                    k = (time.monotonic() - begin) / seconds
                    state['pose'] = (move[0] + (move[1] - move[0]) * k, 1.62, 0.0)
                send()
                rclpy.spin_once(node, timeout_sec=0.01)
                time.sleep(0.09)

        def cells():
            g = grids[-1]
            res, ox, oy = g.info.resolution, g.info.origin.position.x, g.info.origin.position.y
            data = np.array(g.data).reshape(g.info.height, g.info.width)
            j, i = np.nonzero(data == 100)
            x, y = ox + (i + 0.5) * res, oy + (j + 0.5) * res
            return int(((x > BOX[0] - 0.05) & (x < BOX[2] + 0.05) & (y > BOX[1] - 0.05) & (y < BOX[3] + 0.05)).sum())

        client = node.create_client(ChangeState, '/costmap/costmap/change_state')
        if not client.wait_for_service(timeout_sec=15):
            raise RuntimeError('NO_SERVICE')
        if os.environ.get('D5_BACK_WALL'):  # 장애물 뒤 1 m에 벽(실내 장면)
            M.SEGMENTS = list(M.SEGMENTS) + [((2.9, 0.8), (2.9, 2.45))]
        M.LOW, M.LOW_H = [], 0.08
        for transition in (1, 3):
            request = ChangeState.Request()
            request.transition.id = transition
            future = client.call_async(request)
            end = time.monotonic() + 20
            while not future.done() and time.monotonic() < end:
                send()
                rclpy.spin_once(node, timeout_sec=0.05)
            if not future.done() or not future.result().success:
                raise RuntimeError('LIFECYCLE_%d' % transition)
        result = {'variant': variant}
        for name, objects, height in (('1_low_seen', low, 0.08), ('2_low_removed', [], 0.08), ('3_tall_seen', low, 1.0),
                                      ('4_tall_removed', [], 0.08), ('5_low_seen_again', low, 0.08)):
            M.LOW, M.LOW_H = objects, height
            run(4.0)
            result[name] = cells()
        run(6.0, move=(1.0, 1.9 - 0.2 - 0.0))
        run(1.5)
        result['6_low_after_approach_to_0.2m'] = cells()
        result['clear_points_mean'] = int(np.mean(counts))
        (out / ('ghost_%s.json' % variant)).write_text(json.dumps(result))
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


if __name__ == '__main__':
    main()
