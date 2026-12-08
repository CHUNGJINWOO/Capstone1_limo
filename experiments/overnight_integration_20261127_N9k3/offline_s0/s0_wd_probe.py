#!/usr/bin/env python3
"""Watchdog 상태의 mode_policy 시계열 기록(읽기 전용, 상태 토픽만 구독). 사용: s0_wd_probe.py <out.jsonl>"""
import json, sys, time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
rclpy.init(); n = Node('s0_wd_probe'); out = open(sys.argv[1], 'a', buffering=1)


def cb(m):
    d = json.loads(m.data); mp = d.get('mode_policy') or {}
    out.write(json.dumps({'t': time.time(), 'state': d.get('state'), 'mode': mp.get('mode'), 'goal_ok': mp.get('goal_ok'), 'owner': mp.get('goal_owner'), 'last_reject': mp.get('last_reject'), 'rev': mp.get('revision')}) + '\n')


n.create_subscription(String, '/fleet/motion_watchdog/status', cb, 50)
try:
    rclpy.spin(n)
except KeyboardInterrupt:
    pass
