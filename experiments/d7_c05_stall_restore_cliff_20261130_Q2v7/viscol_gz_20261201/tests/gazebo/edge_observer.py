"""Gazebo Edge 쪽 관측 전용 노드: 실제 위치(GT)·Edge Gate 출력·Safety Gate 출력·Gate 상태를 파일로 남긴다. 아무것도 발행하지 않는다.
/cmd_vel_raw = Edge Command Gate 출력, /cmd_vel_locked = 기존 Safety Gate 출력(Gazebo 바퀴로 가는 값). 시각은 벽시각 [s]."""
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String

OUT = sys.argv[1]


def main():
    rclpy.init()
    n = Node('d5_edge_observer')
    files = {k: open(os.path.join(OUT, k + '.csv'), 'a', buffering=1) for k in ('gt', 'gt3d', 'raw', 'locked', 'gate_status', 'odom_lidar')}
    n.create_subscription(Float64MultiArray, '/e2e/ground_truth',
                          lambda m: files['gt'].write('%.4f,%s\n' % (time.time(), ','.join('%.4f' % v for v in m.data))), 10)
    for key, topic in (('raw', '/cmd_vel_raw'), ('locked', '/cmd_vel_locked')):
        n.create_subscription(Twist, topic, lambda m, k=key: files[k].write('%.4f,%.4f,%.4f\n' % (time.time(), m.linear.x, m.angular.z)), 50)
    n.create_subscription(String, '/stall_detector/status_json',
                          lambda m: files['gate_status'].write('%.4f\t%s\n' % (time.time(), m.data)), 10)
    # [Claude-05] LiDAR odom 원값(참값과의 어긋남·정지 흔들림 계산용). 읽기만 한다.
    n.create_subscription(Odometry, '/odometry/lidar_odom', lambda m: files['odom_lidar'].write('%.4f,%.4f,%.4f,%.5f\n' % (
        time.time(), m.pose.pose.position.x, m.pose.pose.position.y,
        2.0 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w))), 20)
    # [Claude-05 viscol] 참값의 높이·기울기(올라타기·전복 확인, tilt_check.py). 읽기만 한다.
    n.create_subscription(Odometry, '/ground_truth/world_odom', lambda m: files['gt3d'].write('%.4f,%.4f,%.4f,%.4f,%.6f,%.6f,%.6f,%.6f\n' % (
        time.time(), m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z,
        m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z, m.pose.pose.orientation.w)), 20)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
