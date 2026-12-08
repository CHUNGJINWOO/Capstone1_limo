#!/usr/bin/env python3
"""[Claude-03] fake_base 사본 + /limo_base/state 5 Hz(파일 $E2E_BASE_STATE의 내용). [원본] [Claude-04 D28] limo_base 모의(시리얼·모터 없음): 노드 /limo_base, 파라미터 guarded_motion(read-only), /cmd_vel 구독.
받은 명령의 '0 아님' 시각을 기록한다. 실제 드라이버의 250 ms 시한은 흉내 내지 않는다."""
import json, os, time
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from geometry_msgs.msg import Twist
from std_msgs.msg import String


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
    # 학습 메모: 시험기가 파일 한 줄을 바꾸면 모의 드라이버의 상태 보고가 바뀐다(실제 MCU·시리얼 아님).
    pub = n.create_publisher(String, '/limo_base/state', 10)
    path = '/tmp/e2e/base_state.txt'
    n.create_timer(0.2, lambda: pub.publish(String(data=(open(path).read().strip() or 'OK') if os.path.exists(path) else 'OK')))
    rclpy.spin(n)


if __name__ == '__main__':
    main()
