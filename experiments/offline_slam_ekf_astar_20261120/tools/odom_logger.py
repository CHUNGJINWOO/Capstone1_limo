#!/usr/bin/env python3
"""Replay helper: log selected nav_msgs/Odometry topics to CSV (t=header stamp, x, y, yaw, vx, wz, pose cov xx/yy/yawyaw). usage: odom_logger.py OUT.csv TOPIC [TOPIC...] --ros-args -p use_sim_time:=true"""
import csv, math, sys
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

class N(Node):
    def __init__(self, out, topics):
        super().__init__('odom_logger')
        self.f = open(out, 'w', newline=''); self.w = csv.writer(self.f); self.w.writerow(['topic', 't', 'x', 'y', 'yaw', 'vx', 'wz', 'cxx', 'cyy', 'cyaw'])
        for t in topics:
            self.create_subscription(Odometry, t, lambda m, t=t: self.cb(t, m), 200)
    def cb(self, t, m):
        p = m.pose.pose; q = p.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.w.writerow([t, f'{m.header.stamp.sec + m.header.stamp.nanosec * 1e-9:.6f}', f'{p.position.x:.5f}', f'{p.position.y:.5f}', f'{yaw:.6f}', f'{m.twist.twist.linear.x:.5f}', f'{m.twist.twist.angular.z:.5f}',
                         f'{m.pose.covariance[0]:.5g}', f'{m.pose.covariance[7]:.5g}', f'{m.pose.covariance[35]:.5g}'])

def main():
    out, topics = sys.argv[1], [a for a in sys.argv[2:] if not a.startswith('-') and '/' in a and not a.startswith('use_sim')]
    topics = [a for a in sys.argv[2:sys.argv.index('--ros-args')]] if '--ros-args' in sys.argv else sys.argv[2:]
    rclpy.init(); n = N(out, topics)
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    n.f.close()

if __name__ == '__main__':
    main()
