#!/usr/bin/env python3
"""[Claude-05 12-02] 후보 Gate를 **실제 rclpy**로 띄워 확인한다(격리 netns 전용, Gazebo·LIMO 없음). 인자: <gate.py> [run_dir:=…]
흐름: 정상 입력 4 s(arm) → 주행 명령 2 s(출력 > 0 확인) → LiDAR 위치만 NaN 2 s → 출력이 0이 된 시각을 잰다.
결과 한 줄 JSON: {armed, drove_before, nan_to_zero_s, drove_after_nan_ticks, errors}"""
import json
import math
import subprocess
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray, String

PARAMS = ['enabled:=true', 'enable_auto_reverse:=false', 'enable_auto_rotate_recovery:=false', 'require_operator_unlatch:=true',
          'depth_mode:=disabled', 'estimator_odom_topic:=/odom_nav2', "input_exclusive_publishers:=['fleet_motion_watchdog']",
          'input_max_abs_linear_x:=0.2', 'input_max_abs_angular_z:=0.6', 'use_sim_time:=false', 'lidar_vel_window_sec:=0.8']


def main():
    gate = sys.argv[1]
    cmd = ['python3', '-s', '-u', gate, '--ros-args', '-r', '__node:=stall_detector_node', '-r', '/cmd_vel:=/cmd_vel_locked']
    for p in PARAMS:
        cmd += ['-p', p]
    log = open(sys.argv[2], 'w')
    proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)
    rclpy.init()
    inputs = Node('smoke_inputs')
    writer = Node('fleet_motion_watchdog')
    pubs = {k: inputs.create_publisher(t, n, 20) for k, t, n in (
        ('scan', LaserScan, '/scan'), ('wheel', Odometry, '/odom'), ('est', Odometry, '/odom_nav2'),
        ('lidar', Odometry, '/odometry/lidar_odom'), ('diag', Float32MultiArray, '/diagnostics/f4_latency'))}
    cmd_pub = writer.create_publisher(Twist, '/cmd_vel_raw', 10)
    seen = {'out': [], 'state': None}
    inputs.create_subscription(Twist, '/cmd_vel_locked', lambda m: seen['out'].append((time.monotonic(), m.linear.x)), 50)
    inputs.create_subscription(String, '/stall_detector/status_json', lambda m: seen.__setitem__('state', json.loads(m.data).get('state')), 10)
    ex = SingleThreadedExecutor()
    ex.add_node(inputs)
    ex.add_node(writer)
    x = [0.0]

    def phase(seconds, v, nan_lidar):
        end, k = time.monotonic() + seconds, 0
        while time.monotonic() < end:
            now = inputs.get_clock().now().to_msg()
            c = Twist()
            c.linear.x = v
            cmd_pub.publish(c)
            for key in ('wheel', 'est'):
                o = Odometry()
                o.header.stamp = now
                o.twist.twist.linear.x = v
                pubs[key].publish(o)
            if k % 5 == 0:
                x[0] += v * 0.1
                s = LaserScan()
                s.header.stamp = now
                s.range_min, s.range_max, s.ranges = 0.1, 10.0, [2.0] * 50
                pubs['scan'].publish(s)
                lo = Odometry()
                lo.header.stamp = now
                lo.pose.pose.position.x = math.nan if nan_lidar else x[0]
                lo.twist.twist.linear.x = math.nan if nan_lidar else v
                pubs['lidar'].publish(lo)
                d = [0.0] * 6
                d[3] = 350.0
                pubs['diag'].publish(Float32MultiArray(data=d))
            k += 1
            t = time.monotonic() + 0.02
            while time.monotonic() < t:
                ex.spin_once(timeout_sec=0.005)

    try:
        phase(14.0, 0.0, False)                       # 감시기 기동·입력 바인딩·arm
        armed = seen['state']
        phase(2.0, 0.1, False)
        t_drive = time.monotonic()
        drove = sum(1 for t, v in seen['out'] if t > t_drive - 1.5 and v > 0)
        t_nan = time.monotonic()
        phase(3.0, 0.1, True)
        after = [(t - t_nan, v) for t, v in seen['out'] if t >= t_nan]
        last_nonzero = max((t for t, v in after if v != 0.0), default=0.0)
        out = {'armed_state': armed, 'drove_before_msgs': drove, 'last_nonzero_after_nan_s': round(last_nonzero, 3),
               'msgs_after_nan': len(after), 'final_state': seen['state']}
    finally:
        proc.send_signal(2)
        try:
            proc.wait(8)
        except subprocess.TimeoutExpired:
            proc.kill()
        rclpy.shutdown()
    print('SMOKE ' + json.dumps(out), flush=True)


if __name__ == '__main__':
    main()
