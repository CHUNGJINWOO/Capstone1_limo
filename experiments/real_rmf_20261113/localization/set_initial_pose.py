#!/usr/bin/env python3
"""Equivalent of RViz '2D Pose Estimate': publishes ONE geometry_msgs/PoseWithCovarianceStamped on /initialpose (frame map).
Touches only AMCL's particle filter (no motor, no Nav2 goal). Use ONLY after the robot is physically at that pose.
  python3 set_initial_pose.py --x 0 --y 0 --yaw-deg 0           # = the recorded session start pose of map_002 (origin of the map frame)
After this: look at the scan/map overlay in RViz, then run tools/confirm_localization.py."""
import argparse
import math
import sys


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--x', type=float, required=True); ap.add_argument('--y', type=float, required=True); ap.add_argument('--yaw-deg', type=float, default=0.0)
    ap.add_argument('--topic', default='/initialpose'); ap.add_argument('--xy-std', type=float, default=0.15); ap.add_argument('--yaw-std-deg', type=float, default=10.0)
    a, ros_args = ap.parse_known_args(argv)
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import PoseWithCovarianceStamped
    rclpy.init(args=ros_args)
    n = Node('set_initial_pose')
    pub = n.create_publisher(PoseWithCovarianceStamped, a.topic, 1)
    m = PoseWithCovarianceStamped(); m.header.frame_id = 'map'
    m.pose.pose.position.x, m.pose.pose.position.y = a.x, a.y
    yaw = math.radians(a.yaw_deg); m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    cov = [0.0] * 36; cov[0] = cov[7] = a.xy_std ** 2; cov[35] = math.radians(a.yaw_std_deg) ** 2; m.pose.covariance = cov
    import time
    for _ in range(5):                                  # a few repeats so a late AMCL subscription still gets it
        m.header.stamp = n.get_clock().now().to_msg(); pub.publish(m); rclpy.spin_once(n, timeout_sec=0.2); time.sleep(0.2)
    n.get_logger().info(f'initial pose published: x={a.x} y={a.y} yaw={a.yaw_deg} deg')
    n.destroy_node(); rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
