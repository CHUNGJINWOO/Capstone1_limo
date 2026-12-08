"""Gazebo Edge 쪽 관측 전용 노드: 실제 위치(GT)·Edge Gate 출력·Safety Gate 출력·Gate 상태를 파일로 남긴다. 아무것도 발행하지 않는다.
/cmd_vel_raw = Edge Command Gate 출력, /cmd_vel_locked = 기존 Safety Gate 출력(Gazebo 바퀴로 가는 값). 시각은 벽시각 [s]."""
import os
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String

OUT = sys.argv[1]


def main():
    rclpy.init()
    n = Node('d5_edge_observer')
    files = {k: open(os.path.join(OUT, k + '.csv'), 'a', buffering=1) for k in ('gt', 'raw', 'locked', 'gate_status')}
    n.create_subscription(Float64MultiArray, '/e2e/ground_truth',
                          lambda m: files['gt'].write('%.4f,%s\n' % (time.time(), ','.join('%.4f' % v for v in m.data))), 10)
    for key, topic in (('raw', '/cmd_vel_raw'), ('locked', '/cmd_vel_locked')):
        n.create_subscription(Twist, topic, lambda m, k=key: files[k].write('%.4f,%.4f,%.4f\n' % (time.time(), m.linear.x, m.angular.z)), 50)
    n.create_subscription(String, '/stall_detector/status_json',
                          lambda m: files['gate_status'].write('%.4f\t%s\n' % (time.time(), m.data)), 10)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
