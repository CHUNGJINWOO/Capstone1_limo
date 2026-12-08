"""가상 포인트 입력 + 실제 ROS 필터·Nav2 costmap. 실물/카메라 영상 시험이 아니다."""
import json
import os
from pathlib import Path
import subprocess
import signal
import threading
import time
import uuid

import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, LaserScan
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header, String
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
import yaml

from limo_depth_obstacles.node import DepthObstacleFilter
from limo_depth_obstacles.configuration import add_camera_layer
from limo_auto_mapping.server import MappingServer


@pytest.mark.skipif(os.environ.get('DEPTH_TRANSPORT_TEST') != '1', reason='isolated ROS sockets required')
def test_filter_costmap_mark_clear_and_camera_failure_gate():
    out = Path(__file__).resolve().parents[1]/'live_runs'/uuid.uuid4().hex[:10]
    out.mkdir(parents=True)
    observation = {'physical_camera': False, 'nav2_costmap': True, 'checks': []}
    fixture = {'local_costmap': {'local_costmap': {'ros__parameters': {'plugins': ['inflation_layer']}}},
               'global_costmap': {'global_costmap': {'ros__parameters': {'plugins': ['inflation_layer']}}}}
    layer = add_camera_layer(fixture, {'min_range': .2, 'max_range': 2.5})[
        'local_costmap']['local_costmap']['ros__parameters']['depth_camera_layer']
    params = {'global_frame': 'base_footprint', 'robot_base_frame': 'base_footprint',
              'use_sim_time': False, 'rolling_window': True, 'width': 6, 'height': 6,
              'resolution': .05, 'robot_radius': .19, 'update_frequency': 10., 'publish_frequency': 10.,
              'always_send_full_costmap': True, 'track_unknown_space': False,
              'plugins': ['lidar', 'depth_camera_layer'], 'depth_camera_layer': layer,
              'lidar': {'plugin': 'nav2_costmap_2d::ObstacleLayer', 'observation_sources': 'scan',
                        'scan': {'topic': '/depth_test/scan', 'data_type': 'LaserScan',
                                 'marking': True, 'clearing': True, 'obstacle_max_range': 2.5,
                                 'raytrace_max_range': 3.0}}}
    paramfile = out/'costmap.yaml'
    paramfile.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
    log = (out/'costmap.log').open('w')
    proc = subprocess.Popen(['ros2', 'run', 'nav2_costmap_2d', 'nav2_costmap_2d',
                             '--ros-args', '--params-file', str(paramfile),
                             '-r', '__node:=depth_test_costmap'], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init(args=['--ros-args', '-p', 'require_depth_ready:=true'])
    filtering, server, helper = DepthObstacleFilter(), MappingServer(), Node('depth_test_source')
    # 기본 SLAM/LiDAR 입력만 모의하고 깊이·TF·필터·costmap은 실제 통신한다.
    server.robot_pose = lambda _: (0., 0.)
    grid = [None]
    statuses = []
    helper.create_subscription(String, '/auto_mapping/depth_status',
                               lambda m: statuses.append(json.loads(m.data)), 10)
    pub = helper.create_publisher(PointCloud2, '/camera/depth/points', qos_profile_sensor_data)
    broadcaster = StaticTransformBroadcaster(helper)
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = 'base_footprint', 'camera_depth_optical_frame'
    tf.header.stamp = helper.get_clock().now().to_msg()
    tf.transform.translation.z = .2
    tf.transform.rotation.x, tf.transform.rotation.y = -.5, .5
    tf.transform.rotation.z, tf.transform.rotation.w = -.5, .5
    laser_tf = TransformStamped()
    laser_tf.header = Header(frame_id='base_footprint', stamp=tf.header.stamp)
    laser_tf.child_frame_id = 'depth_test_laser'
    laser_tf.transform.translation.z = .45
    laser_tf.transform.rotation.w = 1.
    broadcaster.sendTransform([tf, laser_tf])
    laser_pub = helper.create_publisher(LaserScan, '/depth_test/scan', qos_profile_sensor_data)
    points = [[0., 0., 1.], [0., .18, 1.], [0., -.4, 1.]]
    publish = [True]
    def send():
        scan = LaserScan()
        scan.header = Header(frame_id='depth_test_laser', stamp=helper.get_clock().now().to_msg())
        scan.angle_min = 0.;scan.angle_max = 0.;scan.angle_increment = 1.
        scan.range_min = .01;scan.range_max = 4.;scan.ranges = [3.]
        laser_pub.publish(scan)
        if publish[0]:
            header = Header(frame_id='camera_depth_optical_frame', stamp=helper.get_clock().now().to_msg())
            pub.publish(create_cloud_xyz32(header, points))
    helper.create_timer(.1, send)
    executor = MultiThreadedExecutor(num_threads=4)
    for node in (filtering, server, helper):
        executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    def wait(predicate, seconds=15):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            if predicate():
                return
            time.sleep(.05)
        raise AssertionError('Timeout; see '+str(out))

    def ready():
        stamp = helper.get_clock().now().to_msg()
        raw = OccupancyGrid();raw.header.frame_id = 'base_footprint';raw.header.stamp = stamp
        scan = LaserScan();scan.header = raw.header;scan.range_min = .01;scan.range_max = 10.;scan.ranges = [1.]
        for key, msg in (('map', raw), ('costmap', raw), ('scan', scan)):
            server.sample(key, msg)
        return server.ready()

    def cell(x, y=.025):
        g = grid[0]
        if g is None:
            return None
        ix = int((x+.025-g.info.origin.position.x)/g.info.resolution)
        iy = int((y-g.info.origin.position.y)/g.info.resolution)
        return g.data[iy*g.info.width+ix] if 0 <= ix < g.info.width and 0 <= iy < g.info.height else None

    try:
        services = []
        def find_service():
            services[:] = [n for n, types in helper.get_service_names_and_types()
                           if 'lifecycle_msgs/srv/ChangeState' in types]
            return len(services) == 1
        wait(find_service)
        client = helper.create_client(ChangeState, services[0])
        wait(client.service_is_ready)
        for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            request = ChangeState.Request();request.transition.id = transition
            future = client.call_async(request)
            wait(future.done)
            assert future.result().success
        topics = []
        def find_topic():
            topics[:] = [n for n, types in helper.get_topic_names_and_types()
                         if 'nav_msgs/msg/OccupancyGrid' in types and helper.count_publishers(n) > 0]
            observation['published_grid_topics'] = list(topics)
            return len(topics) == 1
        wait(find_topic)
        helper.create_subscription(OccupancyGrid, topics[0], lambda m: grid.__setitem__(0, m),
                                   qos_profile_sensor_data)
        wait(lambda: cell(1.0) == 100 and ready())
        observation['checks'].append('real filter + Nav2 camera voxel marked obstacle; server ready')
        points[:] = [[0., .18, 1.]]  # 유효한 바닥 관측만으로 보강대 높이가 비었다고 하지 않는다.
        wait(lambda: statuses and statuses[-1].get('obstacle_points') == 0)
        time.sleep(.3)
        assert cell(1.0) == 100
        observation['checks'].append('LiDAR free ray and lower floor ray did not erase camera-height obstacle')
        points[:] = [[0., 0., 2.], [0., .18, 2.]]
        wait(lambda: cell(1.0) == 0 and cell(2.0) == 100)
        observation['checks'].append('valid further return cleared former obstacle and marked new one')
        points[:] = [[float('nan'), 0., 1.]]
        wait(lambda: statuses and statuses[-1]['code'] == 'DEPTH_NO_VALID_POINTS' and not ready())
        assert cell(2.0) == 100
        observation['checks'].append('invalid depth did not clear obstacle; mapping ready false')
        points[:] = [[0., 0., 2.]]
        wait(ready)
        publish[0] = False
        wait(lambda: statuses and statuses[-1]['code'] == 'DEPTH_STALE' and not ready())
        observation['checks'].append('depth dropout blocks mapping health check')
    finally:
        executor.shutdown(timeout_sec=5)
        thread.join(timeout=5)
        for node in (filtering, server, helper):
            node.destroy_node()
        rclpy.shutdown()
        try:
            os.killpg(proc.pid, signal.SIGINT)
            proc.wait(timeout=8)
        except ProcessLookupError:
            pass
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait(timeout=3)
        log.close()
        (out/'observation.json').write_text(json.dumps(observation, ensure_ascii=False, indent=2)+'\n')
