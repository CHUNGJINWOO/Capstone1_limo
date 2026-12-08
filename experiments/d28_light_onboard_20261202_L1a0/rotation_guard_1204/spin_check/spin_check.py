#!/usr/bin/env python3
"""[격리] 설치된 Humble behavior_server 의 Spin 충돌 검사를 실행으로 확인한다. 사용: spin_check.py <결과 폴더>
가짜 local costmap/footprint/TF 를 주고 Spin(1.57 rad)을 요청한다. cmd_vel 을 적분해 TF 를 돌린다(가상 로봇).
경우: empty(양성: 돌아야 함) | blocked(차체 주변 전부 치명) | side(좌측에만 치명) / backup_blocked(BackUp 의 충돌 검사 양성 대조, 이동 요청만 하며 모터 없음)
"""
import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point32, PolygonStamped, TransformStamped, Twist
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import BackUp, Spin
from nav2_msgs.msg import Costmap
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage

OUT = Path(sys.argv[1])
PARAMS = """behavior_server:
  ros__parameters:
    costmap_topic: local_costmap/costmap_raw
    footprint_topic: local_costmap/published_footprint
    cycle_frequency: 10.0
    behavior_plugins: [spin, backup]
    spin: {plugin: nav2_behaviors/Spin}
    backup: {plugin: nav2_behaviors/BackUp}
    global_frame: odom
    robot_base_frame: base_footprint
    transform_timeout: 0.3
    simulate_ahead_time: 2.0
    max_rotational_vel: 0.45
    min_rotational_vel: 0.15
    rotational_acc_lim: 1.5
"""


def main():
    (OUT / 'params.yaml').write_text(PARAMS)
    rclpy.init()
    n = rclpy.create_node('spin_check')
    state = dict(yaw=0.0, x=0.0, w=0.0, v=0.0, t=time.monotonic(), case='empty')
    cmds = []
    n.create_subscription(Twist, '/cmd_vel', lambda m: (cmds.append((m.linear.x, m.angular.z)), state.update(w=m.angular.z, v=m.linear.x, ct=time.monotonic())), 50)
    tf = n.create_publisher(TFMessage, '/tf', 100)
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    cost = n.create_publisher(Costmap, '/local_costmap/costmap_raw', latched)
    foot = n.create_publisher(PolygonStamped, '/local_costmap/published_footprint', 10)

    def tick():
        now = time.monotonic()
        dt, state['t'] = now - state['t'], now
        if now - state.get('ct', 0) < 0.3:
            state['yaw'] += state['w'] * dt
            state['x'] += state['v'] * math.cos(state['yaw']) * dt
        stamp = n.get_clock().now().to_msg()
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, 'odom', 'base_footprint'
        t.transform.translation.x = state['x']
        t.transform.rotation.z, t.transform.rotation.w = math.sin(state['yaw'] / 2), math.cos(state['yaw'] / 2)
        tf.publish(TFMessage(transforms=[t]))
        p = PolygonStamped()
        p.header.stamp, p.header.frame_id = stamp, 'odom'
        c, s = math.cos(state['yaw']), math.sin(state['yaw'])
        for x, y in ((0.161, 0.11), (0.161, -0.11), (-0.161, -0.11), (-0.161, 0.11)):
            p.polygon.points.append(Point32(x=state['x'] + c * x - s * y, y=s * x + c * y))
        foot.publish(p)
        m = Costmap()
        m.header.stamp, m.header.frame_id = stamp, 'odom'
        md = m.metadata
        md.resolution, md.size_x, md.size_y = 0.02, 200, 200
        md.origin.position.x = md.origin.position.y = -2.0
        data = [0] * 40000
        for iy in range(200):
            for ix in range(200):
                x, y = -2.0 + (ix + .5) * .02, -2.0 + (iy + .5) * .02
                k = state['case']
                hit = (k == 'blocked' and (abs(x) > 0.175 or abs(y) > 0.125) and math.hypot(x, y) < 0.6) or \
                      (k == 'side' and 0.14 < y < 0.30 and abs(x) < 0.4) or (k == 'backup_blocked' and -0.40 < x < -0.19 and abs(y) < 0.4)
                if hit:
                    data[iy * 200 + ix] = 254
        m.data = data
        cost.publish(m)

    n.create_timer(0.1, tick)

    def spin_for(sec, until=lambda: False):
        end = time.monotonic() + sec
        while time.monotonic() < end and not until():
            rclpy.spin_once(n, timeout_sec=0.02)
        return until()

    server = subprocess.Popen(['/opt/ros/humble/lib/nav2_behaviors/behavior_server', '--ros-args', '--params-file', str(OUT / 'params.yaml')],
                              stdout=(OUT / 'behavior.log').open('x'), stderr=subprocess.STDOUT, start_new_session=True)
    results = []
    try:
        life = n.create_client(ChangeState, '/behavior_server/change_state')
        assert spin_for(20, life.service_is_ready), 'behavior_server 없음'
        for tid in (1, 3):
            req = ChangeState.Request()
            req.transition.id = tid
            f = life.call_async(req)
            assert spin_for(15, f.done) and f.result().success, f'lifecycle {tid} 실패'
        spin = ActionClient(n, Spin, 'spin')
        back = ActionClient(n, BackUp, 'backup')
        for case in ('empty', 'blocked', 'side', 'backup_blocked', 'empty'):
            state.update(case=case, yaw=0.0, x=0.0)
            spin_for(2.0)
            del cmds[:]
            if case == 'backup_blocked':
                goal = BackUp.Goal()
                goal.target.x, goal.speed, goal.time_allowance = 0.3, 0.05, Duration(sec=8)
                client = back
            else:
                goal = Spin.Goal()
                goal.target_yaw, goal.time_allowance = 1.57, Duration(sec=10)
                client = spin
            assert client.wait_for_server(timeout_sec=10)
            f = client.send_goal_async(goal)
            assert spin_for(10, f.done) and f.result().accepted, '목표 거절'
            r = f.result().get_result_async()
            done = spin_for(15, r.done)
            spin_for(0.5)
            results.append(dict(case=case, status=r.result().status if done else None, yaw_rad=round(state['yaw'], 3), x_m=round(state['x'], 3),
                                nonzero_cmds=sum(abs(w) > 1e-3 or abs(v) > 1e-3 for v, w in cmds), cmds=len(cmds)))
            print(json.dumps(results[-1]), flush=True)
    finally:
        os.killpg(server.pid, signal.SIGINT)
        try:
            server.wait(10)
        except subprocess.TimeoutExpired:
            os.killpg(server.pid, signal.SIGKILL)
        (OUT / 'result.json').write_text(json.dumps(results, indent=1))
        n.destroy_node()
        rclpy.shutdown()


main()
