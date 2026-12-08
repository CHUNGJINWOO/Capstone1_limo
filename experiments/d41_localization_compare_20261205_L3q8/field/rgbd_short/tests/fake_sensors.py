#!/usr/bin/env python3
"""격리 시험용 가짜 센서(실제 크기의 빈 영상). 사용: fake_sensors.py [--latch-after 초] [--skip /주제]"""
import argparse
import json
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

ap = argparse.ArgumentParser()
ap.add_argument('--latch-after', type=float)
ap.add_argument('--skip', action='append', default=[])
a = ap.parse_args()
rclpy.init()
n = rclpy.create_node('fake_sensors')
pubs = {}


def add(topic, cls, hz, make, qos=10):
    if topic in a.skip:
        return
    p = n.create_publisher(cls, topic, qos)
    pubs[topic] = p

    def tick():
        m = make()
        if hasattr(m, 'header'):
            m.header.stamp = n.get_clock().now().to_msg()
        p.publish(m)
    n.create_timer(1 / hz, tick)


def image(w, h, enc, bpp):
    m = Image(width=w, height=h, encoding=enc, step=w * bpp)
    m.data = bytes(w * h * bpp)
    return lambda: m


add('/camera/color/image_raw', Image, 15, image(640, 480, 'rgb8', 3))
add('/camera/depth/image_raw', Image, 30, image(640, 400, '16UC1', 2))
add('/camera/color/camera_info', CameraInfo, 15, CameraInfo)
add('/camera/depth/camera_info', CameraInfo, 30, CameraInfo)
add('/odom', Odometry, 50, Odometry)
add('/odometry/filtered', Odometry, 30, Odometry)
add('/imu', Imu, 50, Imu)
add('/scan', LaserScan, 10, LaserScan)
add('/tf', TFMessage, 30, lambda: TFMessage(transforms=[TransformStamped()]))
latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
add('/tf_static', TFMessage, 1, lambda: TFMessage(transforms=[TransformStamped()]), latched)
add('/amcl_pose', PoseWithCovarianceStamped, 2, PoseWithCovarianceStamped, latched)
add('/plan', Path, 1, Path)
t0 = time.monotonic()
add('/safety/status', String, 10, lambda: String(data=json.dumps({'state': 'NORMAL', 'latched': bool(a.latch_after and time.monotonic() - t0 > a.latch_after), 'reason': 'test'})))
rclpy.spin(n)
