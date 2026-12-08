#!/usr/bin/env python3
"""S0 ROS 관측자(읽기 전용, Domain 231). 1 Hz 로 상태를 jsonl 에 기록한다:
 Nav2 NavigateToPose 목표 상태, /cmd_vel_raw·/cmd_vel_locked·/limo_driver/cmd_vel 의 마지막 명령 크기, 시뮬 로봇 참값 자세,
 slam_toolbox·explore 계열 노드 이름, /map 크기·자유/점유 셀. 사용: s0_observe.py <출력 jsonl>  (SIGINT 종료)"""
import json, math, sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Float64MultiArray, String
from action_msgs.msg import GoalStatusArray

rclpy.init(); n = Node('s0_observer'); out = open(sys.argv[1], 'a', buffering=1)
S = {'cmd': {}, 'truth': None, 'goals': None, 'map': None, 'max_abs': {}}
# 주의: /cmd_vel_raw·/fleet/*_cmd_vel 을 구독하면 Agent 의 속도 그래프 잠금 검사(VELOCITY_GRAPH_NOT_LOCKED)에 걸린다 → 하위 출력만 관측.
for t in ('/cmd_vel_locked', '/limo_driver/cmd_vel'):
    def cb(m, t=t):
        S['cmd'][t] = (time.time(), round(m.linear.x, 4), round(m.angular.z, 4))
        S['max_abs'][t] = (max(S['max_abs'].get(t, (0, 0))[0], abs(m.linear.x)), max(S['max_abs'].get(t, (0, 0))[1], abs(m.angular.z)))
    n.create_subscription(Twist, t, cb, 10)
n.create_subscription(Float64MultiArray, '/sim/ground_truth', lambda m: S.__setitem__('truth', [round(v, 3) for v in m.data[:5]]), 10)
tl = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', lambda m: S.__setitem__('goals', [(bytes(g.goal_info.goal_id.uuid).hex()[:8], g.status) for g in m.status_list]), tl)


def on_map(m):
    d = np.array(m.data); S['map'] = {'w': m.info.width, 'h': m.info.height, 'free': int((d == 0).sum()), 'occ': int((d >= 65).sum()), 'unknown': int((d < 0).sum())}


n.create_subscription(OccupancyGrid, '/map', on_map, tl)


prev_gate = [None]


def on_gate(m):
    try:
        d = json.loads(m.data)
    except Exception:
        return
    key = (d.get('state'), d.get('cmd_blocked'), d.get('fault_code') or d.get('reason'), d.get('wheel_odom_stale'), d.get('est_odom_stale'))
    if key != prev_gate[0]:
        prev_gate[0] = key
        out.write(json.dumps({'gate_t': time.time(), 'gate': {k: d.get(k) for k in d if k in ('state', 'cmd_blocked', 'fault_code', 'reason', 'detail', 'wheel_odom_stale', 'est_odom_stale', 'wheel_vx', 'est_vx', 'sensor_ages', 'faults', 'fault_detail', 'input')}}) + '\n')


n.create_subscription(String, '/stall_detector/status_json', on_gate, 50)


def tick():
    now = time.time()
    nodes = sorted(x for x, _ in n.get_node_names_and_namespaces())
    rec = {'t': now, 'truth': S['truth'], 'map': S['map'],
           'goals': S['goals'], 'active_goals': [g for g in (S['goals'] or []) if g[1] in (1, 2, 3)],
           'cmd': {k: (round(now - v[0], 2), v[1], v[2]) for k, v in S['cmd'].items()},
           'mapping_nodes': [x for x in nodes if any(k in x for k in ('slam_toolbox', 'explore', 'frontier'))],
           'writers_driver': sorted({i.node_name for i in n.get_publishers_info_by_topic('/limo_driver/cmd_vel')}),
           'writers_cmd_vel': sorted({i.node_name for i in n.get_publishers_info_by_topic('/cmd_vel')}),
           'writers_raw': sorted({i.node_name for i in n.get_publishers_info_by_topic('/cmd_vel_raw')})}
    out.write(json.dumps(rec) + '\n')


n.create_timer(1.0, tick)
try:
    rclpy.spin(n)
except KeyboardInterrupt:
    pass
out.write(json.dumps({'max_abs': S['max_abs']}) + '\n')
