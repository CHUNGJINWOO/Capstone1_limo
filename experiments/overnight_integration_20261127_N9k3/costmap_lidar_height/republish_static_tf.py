#!/usr/bin/env python3
"""bag 의 /tf_static(remap 으로 /tf_static_bag)을 받아 base_footprint→base_link 의 z 만 바꿔 /tf_static 으로 다시 발행한다.
URDF 기준 base_link 는 바퀴 접지면 위 약 0.145 m(wheel_vertical_offset -0.10 - wheel_radius 0.045)이다. 시험용이며 운영 TF 는 바꾸지 않는다."""
import sys
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from tf2_msgs.msg import TFMessage

Z = float(sys.argv[1])
rclpy.init(); n = Node('tf_static_fix')
q = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
pub = n.create_publisher(TFMessage, '/tf_static', q); acc = {}


def on(m):
    for t in m.transforms:
        if (t.header.frame_id, t.child_frame_id) == ('base_footprint', 'base_link'):
            t.transform.translation.z = Z
        acc[t.child_frame_id] = t
    pub.publish(TFMessage(transforms=list(acc.values())))


n.create_subscription(TFMessage, '/tf_static_bag', on, q)
rclpy.spin(n)
