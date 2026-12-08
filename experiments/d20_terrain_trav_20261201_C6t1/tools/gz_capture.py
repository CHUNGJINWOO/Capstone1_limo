#!/usr/bin/env python3
"""격리 netns 안에서 Gazebo 깊이·IMU를 몇 장 받아 npz로 저장. 사용: gz_capture.py <out.npz> [frames]"""
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu


def main():
    out, want = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 8
    rclpy.init()
    n = Node('terrain_capture')
    depth, imu = [], []
    info = {}

    def on_depth(m):
        if m.encoding != '32FC1':
            info['bad_encoding'] = m.encoding
            return
        depth.append(np.frombuffer(bytes(m.data), np.float32).reshape(m.height, m.width).copy())
        info['frame'] = m.header.frame_id

    def on_imu(m):
        a, w = m.linear_acceleration, m.angular_velocity
        imu.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, w.x, w.y, w.z, a.x, a.y, a.z))

    n.create_subscription(Image, '/terrain/depth', on_depth, qos_profile_sensor_data)
    n.create_subscription(Imu, '/terrain/imu', on_imu, qos_profile_sensor_data)
    end = time.monotonic() + 60
    while rclpy.ok() and time.monotonic() < end and (len(depth) < want + 3 or len(imu) < 120):
        rclpy.spin_once(n, timeout_sec=0.2)
    ok = len(depth) >= want + 3
    if ok:
        np.savez_compressed(out, depth=np.stack(depth[3:3 + want]), imu=np.array(imu), frame=str(info.get('frame')))
    print('captured depth=%d imu=%d ok=%s %s' % (len(depth), len(imu), ok, info))
    n.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 3


if __name__ == '__main__':
    sys.exit(main())
