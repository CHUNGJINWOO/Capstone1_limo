#!/usr/bin/env python3
"""[d52] record_scene.sh 를 실제 ROS 2 그래프에서 시험하기 위한 가짜 sensors 스택(노트북, localhost 전용).

학습 메모: 이름·파라미터·토픽·QoS 만 흉내 낸다. 영상 내용·장치·LIMO 부하를 검증하지 않는다.
사용: ros_fake_stack.py [--output /cmd_vel_locked] [--no-depth] [--seconds 60]
"""
import argparse
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, LaserScan, PointCloud2
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--output', default='/cmd_vel_locked')
    ap.add_argument('--no-depth', action='store_true')
    ap.add_argument('--seconds', type=float, default=60)
    a = ap.parse_args()
    rclpy.init()
    safety = Node('light_safety')
    safety.declare_parameter('output_topic', a.output)
    camera = Node('camera', namespace='camera')
    camera.declare_parameter('depth_align', True)
    tf = StaticTransformBroadcaster(camera)
    items = []
    for parent, child in (('base_link', 'laser_link'), ('base_link', 'camera_link')):
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id, t.transform.rotation.w = parent, child, 1.0
        items.append(t)
    tf.sendTransform(items)

    def every(node, cls, topic, hz, make, qos=qos_profile_sensor_data):
        pub = node.create_publisher(cls, topic, qos)

        def tick():
            m = make()
            if hasattr(m, 'header'):
                m.header.stamp = node.get_clock().now().to_msg()
                m.header.frame_id = 'camera_color_optical_frame'
            pub.publish(m)
        node.create_timer(1.0 / hz, tick)

    pixels = bytes(640 * 400 * 2)
    if not a.no_depth:
        every(camera, Image, '/camera/depth/image_raw', 30, lambda: Image(height=400, width=640, encoding='16UC1', step=1280, data=pixels))
    every(camera, CameraInfo, '/camera/depth/camera_info', 30, lambda: CameraInfo(height=400, width=640))
    every(safety, PointCloud2, '/depth_obstacles/points', 8, PointCloud2)
    every(safety, LaserScan, '/scan', 10, LaserScan)
    every(safety, String, '/safety/status', 10, lambda: String(data='{"state":"INIT"}'), qos=10)
    ex = SingleThreadedExecutor()
    ex.add_node(safety)
    ex.add_node(camera)
    end = time.monotonic() + a.seconds
    while time.monotonic() < end:
        ex.spin_once(timeout_sec=0.05)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
