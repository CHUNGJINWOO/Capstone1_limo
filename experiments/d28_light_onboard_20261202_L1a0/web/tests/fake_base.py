#!/usr/bin/env python3
"""[Claude-04 D28] limo_base 모의(시리얼·모터 없음): 노드 /limo_base, 파라미터 guarded_motion(read-only), /cmd_vel 구독.
받은 명령의 '0 아님' 시각을 기록한다. 실제 드라이버의 250 ms 시한은 흉내 내지 않는다."""
import json, os, time
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from geometry_msgs.msg import Twist


def main():
    rclpy.init()
    n = Node('limo_base')
    n.declare_parameter('guarded_motion', False, ParameterDescriptor(read_only=True))
    last = {'log': 0.0}

    def on_cmd(m):
        now = time.monotonic()
        nz = abs(m.linear.x) > 0.005 or abs(m.angular.z) > 0.02
        if nz or now - last['log'] > 0.5:
            last['log'] = now
            with open(os.environ['E2E_EVENTS'], 'a') as f:
                f.write(json.dumps({'t': now, 'kind': 'base_cmd', 'nonzero': nz}) + '\n')
    n.create_subscription(Twist, '/cmd_vel', on_cmd, 1)
    rclpy.spin(n)


if __name__ == '__main__':
    main()
