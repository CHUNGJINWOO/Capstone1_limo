#!/usr/bin/env python3
"""[모의 전용] Gazebo rgbd_camera·odom·scan → 실차 이름의 토픽 + TF. 참값 궤적은 TUM 파일로 적는다.

사용: sim_adapter.py <참값 파일.tum(아직 없음)> <spawn x> <spawn y> <spawn yaw> [ekf]
  ekf 를 주면 바퀴 odom 은 /odom, 모의 IMU 는 /imu 로만 내고 odom TF 와 /odometry/filtered 는 배포 묶음의 EKF 가 낸다.
학습 메모
  * 컬러·깊이는 한 센서에서 나와 시각·화각이 같다(실차의 렌즈 간 어긋남·잡음·빈 화소는 없다).
  * odom 은 Gazebo DiffDrive 의 바퀴 odom 이다. 실차 EKF 가 아니다. 토픽 이름만 /odometry/filtered 로 맞춘다.
  * 참값은 /gz/dynamic_pose_info 의 limo 자세(월드 좌표)를 시작 자세 기준으로 옮긴 것이다. RTAB-Map 에는 주지 않는다.
"""
import math
import os
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

assert os.environ.get('ROS_LOCALHOST_ONLY') == '1', 'isolated sim only'
W, H, HFOV = 640, 400, 1.15
OPT = 'camera_color_optical_frame'


def tf(parent, child, xyz, q=(0.0, 0.0, 0.0, 1.0), stamp=None):
    t = TransformStamped()
    if stamp is not None:
        t.header.stamp = stamp
    t.header.frame_id, t.child_frame_id = parent, child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = xyz
    t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
    return t


class Adapter(Node):
    def __init__(self, truth, spawn, ekf=False):
        super().__init__('rtab_sim_adapter', parameter_overrides=[Parameter('use_sim_time', value=True)])
        fx = (W / 2) / math.tan(HFOV / 2)
        cx, cy = (W - 1) / 2, (H - 1) / 2
        self.k = [fx, 0.0, cx, 0.0, fx, cy, 0.0, 0.0, 1.0]
        self.p = [fx, 0.0, cx, 0.0, 0.0, fx, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        self.rgb = self.create_publisher(Image, '/camera/color/image_raw', 5)
        self.depth = self.create_publisher(Image, '/camera/depth/image_raw', 5)
        self.cinfo = self.create_publisher(CameraInfo, '/camera/color/camera_info', 5)
        self.dinfo = self.create_publisher(CameraInfo, '/camera/depth/camera_info', 5)
        self.scan = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.ekf = ekf
        self.odom = self.create_publisher(Odometry, '/odom' if ekf else '/odometry/filtered', 20)
        self.imu = self.create_publisher(Imu, '/imu', 50)
        self.br, self.static = TransformBroadcaster(self), StaticTransformBroadcaster(self)
        o = (-0.5, 0.5, -0.5, 0.5)                                  # 광학 좌표(x 오른쪽, y 아래, z 앞)
        self.static.sendTransform([tf('base_footprint', 'laser_link', (0.103, 0.0, 0.116)),
                                   tf('base_footprint', OPT, (0.12, 0.0, 0.145), o), tf('base_footprint', 'imu_link', (0.0, 0.0, 0.05))])
        self.create_subscription(Imu, '/imu_gz', self.on_imu, 50)
        self.create_subscription(Image, '/camera/rgbd/image', self.on_rgb, 5)
        self.create_subscription(Image, '/camera/rgbd/depth_image', self.on_depth, 5)
        self.create_subscription(LaserScan, '/scan_gz', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom_gz', self.on_odom, 20)
        self.create_subscription(TFMessage, '/gz/dynamic_pose_info', self.on_truth, 20)
        self.truth = open(truth, 'x', buffering=1)
        self.spawn, self.last_truth = spawn, 0.0

    def info(self, header):
        return CameraInfo(header=header, width=W, height=H, distortion_model='plumb_bob', d=[0.0] * 5, k=self.k,
                          r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0], p=self.p)

    def on_rgb(self, m):
        m.header.frame_id = OPT
        self.cinfo.publish(self.info(m.header))
        self.rgb.publish(m)

    def on_depth(self, m):
        d = np.frombuffer(bytes(m.data), dtype='<f4')
        ok = np.isfinite(d) & (d > 0) & (d < 8.0)
        mm = np.zeros(d.shape, dtype='<u2')
        mm[ok] = np.rint(d[ok] * 1000.0).astype('<u2')
        out = Image(width=m.width, height=m.height, encoding='16UC1', step=m.width * 2, data=mm.tobytes())
        out.header.stamp, out.header.frame_id = m.header.stamp, OPT
        self.dinfo.publish(self.info(out.header))
        self.depth.publish(out)

    def on_scan(self, m):
        m.header.frame_id = 'laser_link'
        self.scan.publish(m)

    def on_odom(self, m):
        m.header.frame_id, m.child_frame_id = 'odom', 'base_footprint'
        if self.ekf:                                  # 관문이 요구하는 분산(Gazebo 는 0 을 낸다)
            cov = [0.0] * 36
            for i, v in zip((0, 7, 35), (0.01, 0.01, 0.05)):
                cov[i] = v
            m.twist.covariance = cov
        self.odom.publish(m)
        if self.ekf:
            return
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.br.sendTransform(tf('odom', 'base_footprint', (p.x, p.y, 0.0), (q.x, q.y, q.z, q.w), m.header.stamp))

    def on_imu(self, m):
        m.header.frame_id = 'imu_link'
        m.angular_velocity_covariance = [0.001, 0.0, 0.0, 0.0, 0.001, 0.0, 0.0, 0.0, 0.001]
        m.linear_acceleration_covariance = [0.1, 0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.1]
        self.imu.publish(m)

    def on_truth(self, m):
        s = self.get_clock().now().nanoseconds * 1e-9              # 브리지의 자세 묶음에는 시각이 없을 수 있다
        if s <= 0 or s - self.last_truth < 0.05:
            return
        for t in m.transforms:
            if t.child_frame_id == 'limo':
                sx, sy, syaw = self.spawn
                v, q = t.transform.translation, t.transform.rotation
                dx, dy = v.x - sx, v.y - sy
                x, y = math.cos(syaw) * dx + math.sin(syaw) * dy, -math.sin(syaw) * dx + math.cos(syaw) * dy
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)) - syaw
                self.truth.write('%.6f %.5f %.5f 0 0 0 %.6f %.6f\n' % (s, x, y, math.sin(yaw / 2), math.cos(yaw / 2)))
                self.last_truth = s
                return


def main():
    rclpy.init()
    node = Adapter(sys.argv[1], tuple(float(v) for v in sys.argv[2:5]), 'ekf' in sys.argv[5:6])
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


main()
