#!/usr/bin/env python3
"""[Claude-04 D28 v4] slam_toolbox 모의(별도 프로세스: 초기화가 SIGTERM으로 끝내고 launch의 respawn처럼 다시 띄울 수 있게).
노드 /slam_toolbox, /map(지도 크기가 프로세스마다 다름), TF map->odom, /slam_toolbox/serialize_map."""
import os
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from slam_toolbox.srv import SerializePoseGraph
from tf2_ros import TransformBroadcaster


def main():
    rclpy.init()
    n = Node('slam_toolbox')
    pub = n.create_publisher(OccupancyGrid, '/map', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    br = TransformBroadcaster(n)
    width = 40 + os.getpid() % 9

    def send_map():
        g = OccupancyGrid(); g.header.frame_id = 'map'; g.header.stamp = n.get_clock().now().to_msg()
        g.info.resolution = 0.05; g.info.width, g.info.height = width, 30; g.info.origin.orientation.w = 1.0
        g.data = [100 if (x in (0, width - 1) or y in (0, 29)) else 0 for y in range(30) for x in range(width)]
        pub.publish(g)

    def tf():
        for parent, child in (('map', 'odom'), ('odom', 'base_footprint')):
            t = TransformStamped(); t.header.stamp = n.get_clock().now().to_msg(); t.header.frame_id = parent; t.child_frame_id = child
            t.transform.rotation.w = 1.0; br.sendTransform(t)
    n.create_timer(1.0, send_map); n.create_timer(0.05, tf)

    def serialize(req, res):
        for ext in ('posegraph', 'data'):
            with open(req.filename + '.' + ext, 'wb') as f:
                f.write(b'fake-' + ext.encode())
        res.result = 0
        return res
    n.create_service(SerializePoseGraph, '/slam_toolbox/serialize_map', serialize)
    rclpy.spin(n)


if __name__ == '__main__':
    main()
