#!/usr/bin/env python3
"""Replay helper (isolated domain only): forwards the bag's /tf_bag to /tf WITHOUT the recorded map->odom (so the SLAM under test is the only
map->odom publisher, preserving the single-TF-publisher rule), and logs map->odom (from the SLAM under test) and odom->base_footprint to a CSV."""
import csv, sys
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage


class N(Node):
    def __init__(self, out):
        super().__init__('tf_filter_logger')
        q = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(TFMessage, '/tf', q)
        self.create_subscription(TFMessage, '/tf_bag', self.on_bag, q)
        self.create_subscription(TFMessage, '/tf', self.on_tf, q)
        self.f = open(out, 'w', newline=''); self.w = csv.writer(self.f); self.w.writerow(['kind', 't', 'x', 'y', 'qz', 'qw'])
        self.n = 0

    def on_bag(self, m):
        keep = [t for t in m.transforms if not (t.header.frame_id == 'map' and t.child_frame_id == 'odom')]
        if keep:
            self.pub.publish(TFMessage(transforms=keep))

    def on_tf(self, m):
        for t in m.transforms:
            k = 'map_odom' if (t.header.frame_id, t.child_frame_id) == ('map', 'odom') else 'odom_base' if (t.header.frame_id, t.child_frame_id) == ('odom', 'base_footprint') else None
            if k:
                s = t.header.stamp
                self.w.writerow([k, f'{s.sec + s.nanosec * 1e-9:.6f}', f'{t.transform.translation.x:.5f}', f'{t.transform.translation.y:.5f}', f'{t.transform.rotation.z:.6f}', f'{t.transform.rotation.w:.6f}'])
                self.n += 1
                if self.n % 500 == 0:
                    self.f.flush()


def main():
    rclpy.init(); n = N(sys.argv[1])
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.f.close()


if __name__ == '__main__':
    main()
