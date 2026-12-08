#!/usr/bin/env python3
"""[Claude-05 12-02] 실제 Nav2(Humble) costmap 노드로 '한 층' 대 '나눈 층'을 비교한다. 합성 입력, 격리 netns에서만 실행.
단계: ① LiDAR(2 m 벽)+Depth 낮은 장애물(1 m) ② Depth가 그 장애물을 더 못 봄(빈 점군) ③ 그 뒤 바닥이 보임(치워짐).
사용: unshare -r -n bash tests/run_costmap_test.sh"""
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster

HERE = Path(__file__).resolve().parents[1]
OUT = Path(os.environ['D5_OUT'])
BOX = (1.0, 0.0)


def params(kind):
    frag = yaml.safe_load((HERE / 'config/costmap_depth_layers.yaml').read_text())
    base = dict(update_frequency=5.0, publish_frequency=5.0, global_frame='odom', robot_base_frame='base_footprint',
                rolling_window=True, width=5, height=5, resolution=0.05, robot_radius=0.18, transform_tolerance=0.5,
                always_send_full_costmap=True, use_sim_time=False)
    if kind == 'separate':
        base.update(plugins=['scan_layer', 'depth_layer'], **frag)
    else:  # 기존 integrated_nav2_params.yaml 방식: 한 층에 두 센서
        scan = frag['scan_layer']['scan']
        depth = dict(frag['depth_layer']['depth_mark'], clearing=True, raytrace_max_range=3.0)
        depth.pop('sensor_frame')
        base.update(plugins=['obstacle_layer'], obstacle_layer=dict(plugin='nav2_costmap_2d::ObstacleLayer', enabled=True,
                    observation_sources='scan depth_obstacles', scan=scan, depth_obstacles=depth))
    path = OUT / ('params_%s.yaml' % kind)
    path.write_text(yaml.safe_dump({'costmap': {'costmap': {'ros__parameters': base}}}))
    return path


def run(kind, node):
    log = (OUT / ('costmap_%s.log' % kind)).open('w')
    proc = subprocess.Popen(['/opt/ros/humble/lib/nav2_costmap_2d/nav2_costmap_2d', '--ros-args', '--params-file', str(params(kind))],
                            stdout=log, stderr=subprocess.STDOUT)
    grid = []
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    sub = node.create_subscription(OccupancyGrid, '/costmap/costmap', lambda m: grid.append(m), latched)
    try:
        client = node.create_client(ChangeState, '/costmap/costmap/change_state')
        if not client.wait_for_service(timeout_sec=15):
            return {'error': 'NO_COSTMAP_SERVICE'}
        scan_pub = node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        mark = node.create_publisher(PointCloud2, '/depth_obstacles/points', 5)
        clear = node.create_publisher(PointCloud2, '/depth_obstacles/clearing_points', 5)
        for transition in (1, 3):  # configure, activate
            request = ChangeState.Request()
            request.transition.id = transition
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=15)
            if not future.done() or not future.result().success:
                return {'error': 'LIFECYCLE_%d' % transition}
        box = [(BOX[0] + dx, BOX[1] + dy, 0.06) for dx in (0.0, 0.05) for dy in (-0.05, 0.0, 0.05)]
        floor = [(1.8, 0.02 * i, 0.0) for i in range(-8, 9)]
        out = {}
        for phase, obstacles, ground in (('1_box_visible', box, []), ('2_box_out_of_view', [], []),
                                         ('3_box_removed_floor_seen', [], floor)):
            end = time.monotonic() + 4.0
            while time.monotonic() < end:
                stamp = node.get_clock().now().to_msg()
                scan = LaserScan(angle_min=-math.radians(110), angle_max=math.radians(110), angle_increment=math.radians(0.5),
                                 range_min=0.05, range_max=12.0)
                scan.header = Header(stamp=stamp, frame_id='laser_link')
                scan.ranges = [2.0 - 0.103] * 441
                scan_pub.publish(scan)
                header = Header(stamp=stamp, frame_id='base_footprint')
                mark.publish(point_cloud2.create_cloud_xyz32(header, obstacles))
                clear.publish(point_cloud2.create_cloud_xyz32(header, ground))
                rclpy.spin_once(node, timeout_sec=0.02)
                time.sleep(0.08)
            if not grid:
                return {'error': 'NO_GRID', 'phase': phase}
            g = grid[-1]
            res, ox, oy = g.info.resolution, g.info.origin.position.x, g.info.origin.position.y

            def count(cx, cy, r=0.08):
                n = 0
                for j in range(g.info.height):
                    for i in range(g.info.width):
                        if abs(ox + (i + 0.5) * res - cx) <= r and abs(oy + (j + 0.5) * res - cy) <= r:
                            n += g.data[j * g.info.width + i] == 100
                return n
            out[phase] = {'box_lethal_cells': count(BOX[0] + 0.025, BOX[1]), 'wall_lethal_cells': count(2.0, 0.0, 0.12)}
        return out
    finally:
        node.destroy_subscription(sub)
        proc.send_signal(2)
        try:
            proc.wait(10)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(5)
        log.close()


def main():
    rclpy.init()
    node = rclpy.create_node('costmap_layers_test')
    tf = StaticTransformBroadcaster(node)
    sends = []
    for parent, child, x, z in (('odom', 'base_footprint', 0.0, 0.0), ('base_footprint', 'laser_link', 0.103, 0.161),
                                ('base_footprint', 'camera_link', 0.084, 0.192)):
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = parent, child
        t.header.stamp = node.get_clock().now().to_msg()
        t.transform.translation.x, t.transform.translation.z = x, z
        sends.append(t)
    tf.sendTransform(sends)
    kind = sys.argv[1]  # 설정마다 별도 프로세스: 같은 이름의 앞 노드 서비스가 남아 있으면 요청이 그쪽으로 간다(c1에서 실패).
    result = {kind: run(kind, node)}
    (OUT / ('result_%s.json' % kind)).write_text(json.dumps(result, indent=1))
    print(json.dumps(result))
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
