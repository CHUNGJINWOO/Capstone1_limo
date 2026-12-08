"""edge_observer.py + Motion Watchdog 상태 기록($OUT/wd_status.csv: 벽시각\\tJSON). 발행 없음."""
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
    files = {k: open(os.path.join(OUT, k + '.csv'), 'a', buffering=1) for k in ('gt', 'raw', 'locked', 'nav', 'gate_status', 'wd_status')}
    n.create_subscription(Float64MultiArray, '/e2e/ground_truth',
                          lambda m: files['gt'].write('%.4f,%s\n' % (time.time(), ','.join('%.4f' % v for v in m.data))), 10)
    for key, topic in (('nav', '/fleet/nav_cmd_vel'), ('raw', '/cmd_vel_raw'), ('locked', '/cmd_vel_locked')):
        n.create_subscription(Twist, topic, lambda m, k=key: files[k].write('%.4f,%.4f,%.4f\n' % (time.time(), m.linear.x, m.angular.z)), 50)
    for key, topic in (('gate_status', '/stall_detector/status_json'), ('wd_status', '/fleet/motion_watchdog/status')):
        n.create_subscription(String, topic, lambda m, k=key: files[k].write('%.4f\t%s\n' % (time.time(), m.data)), 10)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
