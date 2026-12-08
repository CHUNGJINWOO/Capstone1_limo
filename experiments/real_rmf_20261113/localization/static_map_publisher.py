#!/usr/bin/env python3
"""Single /map authority for the localization configuration: publishes the SAVED map_002 as nav_msgs/OccupancyGrid at 1 Hz
(transient_local) so that (a) AMCL receives it, (b) the real bundle's supervisor, which requires `/map` age <= 4 s, sees a live map
(nav2 map_server publishes only once), (c) the Mission Manager Agent uploads it. It reads the YAML/PGM that the map hash is bound to,
verifies the PGM sha256 against --expect-pgm-sha256 and the canonical content hash against --expect-content-sha256 BEFORE publishing
anything, and refuses to start otherwise (no silent publishing of a wrong map).

  python3 static_map_publisher.py --map-yaml map_002.yaml --expect-pgm-sha256 <hex> --expect-content-sha256 <hex>
Run on the ROS 2 Humble environment of the robot (rclpy, nav_msgs). Not executed on the real robot so far."""
import argparse
import hashlib
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))


def load_map(yaml_path):
    import yaml
    from limo_rmf_real import map_identity as mi
    y = yaml.safe_load(open(yaml_path))
    pgm = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), y['image'])
    sha = hashlib.sha256(open(pgm, 'rb').read()).hexdigest()
    canon = mi.canonical_from_pgm_array(mi.read_pgm(pgm))
    return y, canon, sha, mi.content_sha256(canon)


def to_occupancy(canon):
    """canonical (free 255 / occupied 0 / unknown 128, row 0 = top) -> OccupancyGrid data (row-major, row 0 = bottom): 0 / 100 / -1"""
    import numpy as np
    flipped = canon[::-1, :]
    out = np.full(flipped.shape, -1, np.int8)
    out[flipped == 255] = 0
    out[flipped == 0] = 100
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--map-yaml', required=True); ap.add_argument('--expect-pgm-sha256', required=True); ap.add_argument('--expect-content-sha256', required=True)
    ap.add_argument('--rate-hz', type=float, default=1.0); ap.add_argument('--topic', default='/map')
    a, ros_args = ap.parse_known_args(argv)
    y, canon, sha, chash = load_map(a.map_yaml)
    if sha != a.expect_pgm_sha256 or chash != a.expect_content_sha256:
        print(f'ABORT: map file does not match the expected saved map_002 (pgm {sha[:12]} vs {a.expect_pgm_sha256[:12]}, content {chash[:12]} vs {a.expect_content_sha256[:12]})')
        return 3
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
    from nav_msgs.msg import OccupancyGrid
    data = to_occupancy(canon)
    rclpy.init(args=ros_args)
    n = Node('static_map_publisher')
    pub = n.create_publisher(OccupancyGrid, a.topic, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                                                  reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST))
    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.info.resolution = float(y['resolution']); msg.info.width = int(canon.shape[1]); msg.info.height = int(canon.shape[0])
    msg.info.origin.position.x, msg.info.origin.position.y = float(y['origin'][0]), float(y['origin'][1])
    msg.info.origin.orientation.w = 1.0
    msg.data = data.flatten().tolist()

    def tick():
        msg.header.stamp = n.get_clock().now().to_msg(); msg.info.map_load_time = msg.header.stamp; pub.publish(msg)
    n.create_timer(1.0 / a.rate_hz, tick)
    n.get_logger().info(f'publishing SAVED map on {a.topic} at {a.rate_hz} Hz: map_id content sha {chash[:12]}, pgm sha {sha[:12]}, {msg.info.width}x{msg.info.height}')
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node(); rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
