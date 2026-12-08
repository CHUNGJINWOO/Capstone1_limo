#!/usr/bin/env python3
"""[모의 전용] AMCL 대신 Gazebo 참값으로 map->odom TF 를 낸다. 제어기 비교에서 위치추정 오차를 빼기 위한 것이며 실차에는 쓰지 않는다.

학습 메모: map->base = 참값, odom->base = EKF 추정. 따라서 map->odom = (map->base) ∘ (odom->base)^-1.
"""
import math
import os

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

assert os.environ.get('ROS_LOCALHOST_ONLY') == '1' and os.environ.get('IGN_PARTITION'), 'isolated sim only'


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    rclpy.init()
    n = Node('sim_truth_map_tf', parameter_overrides=[Parameter('use_sim_time', value=True)])
    buf = Buffer()
    TransformListener(buf, n)
    br = TransformBroadcaster(n)
    last = [0.0]

    def on(m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if t - last[0] < 0.04:
            return
        try:
            ob = buf.lookup_transform('odom', 'base_footprint', Time())
        except TransformException:
            return
        last[0] = t
        p = m.pose.pose.position
        th = yaw(m.pose.pose.orientation) - yaw(ob.transform.rotation)
        c, s = math.cos(th), math.sin(th)
        out = TransformStamped()
        out.header.stamp = (Time.from_msg(m.header.stamp) + Duration(seconds=0.2)).to_msg()     # AMCL 의 transform_tolerance 처럼 약간 앞선 시각
        out.header.frame_id, out.child_frame_id = 'map', 'odom'
        out.transform.translation.x = p.x - (c * ob.transform.translation.x - s * ob.transform.translation.y)
        out.transform.translation.y = p.y - (s * ob.transform.translation.x + c * ob.transform.translation.y)
        out.transform.rotation.z, out.transform.rotation.w = math.sin(th / 2), math.cos(th / 2)
        br.sendTransform(out)

    n.create_subscription(Odometry, '/ground_truth/world_odom', on, 20)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


main()
