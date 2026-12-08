#!/usr/bin/env python3
"""12-03 MC 2F rosbag의 EKF 입력(관문 통과 /localization/*_gated)을 격리 도메인에서 다시 흘려, 설정별 /odometry/filtered를 비교한다.

학습 메모
  * bag은 읽기만 한다. ROS_LOCALHOST_ONLY=1 + 전용 ROS_DOMAIN_ID로 다른 시험·실차와 섞이지 않는다.
  * use_sim_time + `ros2 bag play --clock`: 필터가 '기록 당시의 시간'으로 돈다. --rate로 빨리 돌려도 계산상의 시간은 같다.
  * toggle 모드: 입력이 SILENCE_S 이상 끊기면 robot_localization의 ~/toggle 서비스로 처리를 끄고, 다시 들어오면 켠다(후보 감시 동작의 모사).
사용: replay_ekf.py <bag 폴더> <ekf yaml> <도메인> <시작 offset s> <길이 s> <결과 json> [plain|toggle] [rate]
"""
import json
import math
import os
import signal
import subprocess
import sys
import time

BAG, YAML, DOMAIN, OFFSET, LENGTH, OUT = sys.argv[1:7]
MODE = sys.argv[7] if len(sys.argv) > 7 else 'plain'
RATE = float(sys.argv[8]) if len(sys.argv) > 8 else 3.0
os.environ.update(ROS_DOMAIN_ID=DOMAIN, ROS_LOCALHOST_ONLY='1')
SILENCE_S = 0.5

import rclpy                                                    # noqa: E402  (환경 설정 뒤에 import)
from nav_msgs.msg import Odometry                               # noqa: E402
from rclpy.parameter import Parameter                           # noqa: E402
from robot_localization.srv import ToggleFilterProcessing       # noqa: E402


def main():
    rclpy.init()
    node = rclpy.create_node('replay_probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
    rows, state = [], {'rx': None, 'on': True, 'toggles': []}

    def now():
        return node.get_clock().now().nanoseconds / 1e9

    def on_out(m):
        p, q, t = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
        rows.append((m.header.stamp.sec + m.header.stamp.nanosec / 1e9, p.x, p.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                     t.linear.x, t.angular.z, m.pose.covariance[0]))

    toggle = node.create_client(ToggleFilterProcessing, '/toggle')

    def set_filter(on):
        state['on'] = on
        req = ToggleFilterProcessing.Request()
        req.on = on
        toggle.call_async(req)
        state['toggles'].append((now(), on))

    def on_in(_m):
        state['rx'] = now()
        if MODE == 'toggle' and not state['on']:
            set_filter(True)

    node.create_subscription(Odometry, '/odometry/filtered', on_out, 100)
    node.create_subscription(Odometry, '/localization/odom_gated', on_in, 100)
    quiet = dict(stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    ekf = subprocess.Popen(['ros2', 'run', 'robot_localization', 'ekf_node', '--ros-args', '-r', '__node:=ekf_filter_node',
                            '--params-file', YAML, '-p', 'use_sim_time:=true'], **quiet)
    time.sleep(3)
    services = [n for n, _ in node.get_service_names_and_types() if n.split('/')[-1] in ('toggle', 'set_pose', 'enable')]
    play = subprocess.Popen(['ros2', 'bag', 'play', BAG, '--clock', '200', '--rate', str(RATE), '--start-offset', OFFSET,
                             '--topics', '/localization/odom_gated', '/localization/imu_gated'], **quiet)
    t0 = None
    wall_end = time.time() + float(LENGTH) / RATE + 60
    try:
        while time.time() < wall_end and play.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.02)
            t = now()
            if t <= 0:
                continue
            t0 = t0 or t
            if MODE == 'toggle' and state['on'] and state['rx'] and t - state['rx'] > SILENCE_S and toggle.service_is_ready():
                set_filter(False)
            if t - t0 > float(LENGTH):
                break
    finally:
        for proc in (play, ekf):
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
        for proc in (play, ekf):
            try:
                proc.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
        json.dump({'yaml': YAML, 'mode': MODE, 't0': t0, 'services': services, 'toggles': state['toggles'], 'rows': rows}, open(OUT, 'x'))
        print(MODE, os.path.basename(YAML), 'rows', len(rows), 'services', services, 'toggles', len(state['toggles']))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
