"""실제 ROS 토픽·서비스 + 모의 AMCL/SLAM. 실제 위치 추정/주행 성능 검사는 아니다."""
import math
import os
import threading
import time
from types import SimpleNamespace as NS

import pytest
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from std_srvs.srv import Empty
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
import yaml

import limo_auto_mapping.resume as resume
from test_localization import room, scan_for_room


@pytest.mark.skipif(os.environ.get('MAPPING_TRANSPORT_TEST') != '1', reason='isolated ROS domain required')
@pytest.mark.parametrize('mode', ['success', 'uncertain', 'bad_handoff', 'disagree', 'moved', 'conflict'])
def test_relocalization_handoff_and_fail_closed(tmp_path, monkeypatch, mode):
    prefix = tmp_path/'C103'
    for ext in ('.posegraph', '.data'):
        prefix.with_suffix(ext).write_text('mock graph, not real SLAM data')
    prefix.with_suffix('.yaml').write_text('image: C103.pgm\n')
    prefix.with_suffix('.pgm').write_text('mock image')
    config = tmp_path/'config'
    config.mkdir()
    (config/'nav2_explore_params.yaml').write_text(yaml.safe_dump({
        'amcl': {'ros__parameters': {'global_frame_id': 'map', 'odom_frame_id': 'odom',
                                   'base_frame_id': 'base_link'}},
        'global_costmap': {'global_costmap': {'ros__parameters': {'robot_radius': .19}}}}))
    monkeypatch.setattr(resume, 'get_package_share_directory', lambda _: str(tmp_path))
    args = ['--ros-args', '-p', 'posegraph:='+str(prefix), '-p', 'stable_sec:=0.2',
            '-p', 'stable_samples:=3', '-p', 'localization_timeout_sec:=4.0',
            '-p', 'mapping_ready_timeout_sec:=6.0']
    rclpy.init(args=args)
    node = resume.ResumeMapping()
    mock = Node('resume_mock_backend')
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    grid_pub = mock.create_publisher(OccupancyGrid, '/map', latched)
    scan_pub = mock.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
    pose_pub = mock.create_publisher(PoseWithCovarianceStamped, '/amcl_pose', latched)
    broadcaster = TransformBroadcaster(mock)
    static = StaticTransformBroadcaster(mock)
    fixed = TransformStamped()
    fixed.header.frame_id, fixed.child_frame_id = 'base_link', 'laser_link'
    fixed.transform.rotation.w = 1.
    static.sendTransform(fixed)
    state = {'stage': 'idle', 'resets': 0}
    events, ready = [], []
    mock.create_subscription(Bool, '/auto_mapping/localization_ready', lambda m: ready.append(m.data), latched)

    def reset(_request, response):
        state['resets'] += 1
        return response

    def active(_request, response):
        response.current_state.id = 3
        return response

    services = [mock.create_service(Empty, '/reinitialize_global_localization', reset),
                mock.create_service(Empty, '/request_nomotion_update', lambda _q, r: r),
                mock.create_service(GetState, '/amcl/get_state', active)]
    source_grid, source_scan = room(), scan_for_room()

    def publish():
        now = mock.get_clock().now().to_msg()
        odom = TransformStamped()
        odom.header.stamp = now
        odom.header.frame_id, odom.child_frame_id = 'odom', 'base_link'
        odom.transform.rotation.w = 1.
        if mode == 'moved' and state['resets']:
            odom.transform.translation.x = .2
        broadcaster.sendTransform(odom)
        if state['stage'] == 'idle':
            return
        tf = TransformStamped()
        tf.header.stamp = now
        tf.header.frame_id, tf.child_frame_id = 'map', 'odom'
        localized_x = 5.8 if mode == 'disagree' and state['resets'] >= 2 else 5.
        tf.transform.translation.x = 6. if mode == 'bad_handoff' and state['stage'] == 'mapping' else localized_x
        tf.transform.translation.y = 5.
        tf.transform.rotation.w = 1.
        broadcaster.sendTransform(tf)
        grid = OccupancyGrid()
        grid.header.frame_id, grid.header.stamp = 'map', now
        grid.info.width = grid.info.height = 100
        grid.info.resolution, grid.info.origin.orientation.w = .1, 1.
        grid.data = source_grid.data
        grid_pub.publish(grid)
        scan = LaserScan()
        scan.header.frame_id, scan.header.stamp = 'laser_link', now
        scan.angle_min, scan.angle_increment = source_scan.angle_min, source_scan.angle_increment
        scan.range_min, scan.range_max = .05, 12.
        scan.ranges = scan_for_room((localized_x, 5., 0.)).ranges if mode == 'disagree' else source_scan.ranges
        scan_pub.publish(scan)
        if state['stage'] == 'localization' and state['resets']:
            pose = PoseWithCovarianceStamped()
            pose.header.frame_id, pose.header.stamp = 'map', now
            pose.pose.pose.position.x, pose.pose.pose.position.y = localized_x, 5.
            pose.pose.pose.orientation.w = 1.
            variance = 10. if mode == 'uncertain' else .001
            pose.pose.covariance[0] = pose.pose.covariance[7] = pose.pose.covariance[35] = variance
            pose_pub.publish(pose)

    timer = mock.create_timer(.1, publish)
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(mock)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    def launch(command):
        assert node.child is None
        stage = 'localization' if command[3] == 'localization_launch.py' else 'mapping'
        events.append(('launch', stage))
        state['stage'] = stage
        node.child = NS(poll=lambda: None)
        if stage == 'mapping':
            assert state['resets'] == 2
            assert events[-2] == ('stop', 'localization')
            assert 'require_localization_ready:=true' in command
            assert any(arg.startswith('start_pose:=[5.0, 5.0') for arg in command)

    def stop_stack():
        events.append(('stop', state['stage']))
        if mode == 'success' and state['stage'] == 'localization':
            time.sleep(2.2)  # 자식 종료가 늦어져 TF 콜백 처리가 잠깐 멈춘 상황을 재현한다.
        state['stage'], node.child = 'idle', None

    monkeypatch.setattr(node, 'launch', launch)
    monkeypatch.setattr(node, 'stop_stack', stop_stack)
    original_spin = node.spin

    def spin():
        if True in ready:
            node.stopping = True
        original_spin()

    monkeypatch.setattr(node, 'spin', spin)
    if mode == 'conflict':
        monkeypatch.setattr(node, 'get_node_names', lambda: ['slam_toolbox'])
    try:
        if mode == 'conflict':
            with pytest.raises(RuntimeError, match='Stop existing'):
                node.run()
            assert not node.owns_stack and not ready and not events
        elif mode == 'success':
            with pytest.raises(InterruptedError):
                node.run()
            assert True in ready
        elif mode in ('uncertain', 'bad_handoff'):
            with pytest.raises(TimeoutError):
                node.run()
            assert True not in ready
            if mode == 'uncertain':
                assert ('launch', 'mapping') not in events
        else:
            with pytest.raises(RuntimeError, match='disagree|moved'):
                node.run()
            assert True not in ready and ('launch', 'mapping') not in events
    finally:
        node.stop_stack()
        executor.shutdown(timeout_sec=5)
        thread.join(timeout=5)
        for srv in services:
            mock.destroy_service(srv)
        timer.cancel()
        node.destroy_node()
        mock.destroy_node()
        rclpy.shutdown()
