"""합성 지도/scan으로 실제 Nav2 AMCL을 기동한다. SLAM·주행·실물 검사는 아니다."""
import math
import os
import threading
from pathlib import Path

import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
import yaml

import limo_auto_mapping.resume as resume
from limo_auto_mapping.localization import close_pose


@pytest.mark.skipif(os.environ.get('MAPPING_REAL_AMCL_TEST') != '1', reason='explicit real AMCL synthetic test')
def test_real_amcl_global_localization_on_synthetic_map(tmp_path, monkeypatch):
    n, res = 100, .1
    data = [100 if x in (0, n-1) or y in (0, n-1) else 0
            for y in range(n) for x in range(n)]
    for x0, x1, y0, y1 in [(15, 30, 55, 65), (60, 65, 20, 40), (72, 90, 70, 74)]:
        for y in range(y0, y1):
            for x in range(x0, x1):
                data[y*n+x] = 100
    prefix = tmp_path/'synthetic'
    for ext in ('.posegraph', '.data'):
        prefix.with_suffix(ext).write_text('placeholder: SLAM stage is deliberately not started in this test')
    pixels = bytes(0 if data[y*n+x] else 254 for y in range(n-1, -1, -1) for x in range(n))
    prefix.with_suffix('.pgm').write_bytes(b'P5\n100 100\n255\n'+pixels)
    prefix.with_suffix('.yaml').write_text(yaml.safe_dump({'image': 'synthetic.pgm', 'resolution': res,
        'origin': [0., 0., 0.], 'negate': 0, 'occupied_thresh': .65, 'free_thresh': .25}))
    source = Path(__file__).resolve().parents[4]/'capstone_ws_10_21/src/limo_capstone/config/nav2_explore_params.yaml'
    (tmp_path/'config').mkdir()
    (tmp_path/'config/nav2_explore_params.yaml').write_bytes(source.read_bytes())
    monkeypatch.setattr(resume, 'get_package_share_directory', lambda _: str(tmp_path))
    robot = (4.2, 3.1, .4)
    ranges = []
    for i in range(360):
        theta = robot[2]-math.pi+i*math.pi/180
        r = .1
        while r < 12.:
            x, y = int((robot[0]+r*math.cos(theta))/res), int((robot[1]+r*math.sin(theta))/res)
            if not (0 <= x < n and 0 <= y < n) or data[y*n+x]:
                break
            r += .02
        ranges.append(r)
    rclpy.init(args=['--ros-args', '-p', 'posegraph:='+str(prefix), '-p', 'stable_sec:=2.0',
                    '-p', 'stable_samples:=3', '-p', 'localization_timeout_sec:=45.0'])
    node = resume.ResumeMapping()
    sensor = Node('synthetic_scan_source')
    publisher = sensor.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
    broadcaster, static = TransformBroadcaster(sensor), StaticTransformBroadcaster(sensor)
    fixed = TransformStamped()
    fixed.header.frame_id, fixed.child_frame_id = 'base_link', 'laser_link'
    fixed.transform.rotation.w = 1.
    static.sendTransform(fixed)

    def publish():
        now = sensor.get_clock().now().to_msg()
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = now, 'odom', 'base_link'
        t.transform.rotation.w = 1.
        broadcaster.sendTransform(t)
        scan = LaserScan()
        scan.header.stamp, scan.header.frame_id = now, 'laser_link'
        scan.angle_min, scan.angle_increment, scan.angle_max = -math.pi, math.pi/180, math.pi-math.pi/180
        scan.range_min, scan.range_max, scan.scan_time = .05, 12., .1
        scan.ranges = ranges
        publisher.publish(scan)

    timer = sensor.create_timer(.1, publish)
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(sensor)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    launch = node.launch
    found = []

    def start(command):
        if command[3] == 'auto_mapping.launch.py':
            import json
            estimate = json.loads(next(s.split(':=', 1)[1] for s in command if s.startswith('start_pose:=')))
            assert close_pose(robot, estimate, .25, .20), estimate
            found.append(estimate)
            raise RuntimeError('synthetic AMCL success; intentionally stop before SLAM')
        launch(command)

    monkeypatch.setattr(node, 'launch', start)
    try:
        with pytest.raises(RuntimeError, match='synthetic AMCL success'):
            node.run()
        assert found
    finally:
        node.stop_stack()
        executor.shutdown(timeout_sec=5)
        thread.join(timeout=5)
        timer.cancel()
        node.destroy_node()
        sensor.destroy_node()
        rclpy.shutdown()
