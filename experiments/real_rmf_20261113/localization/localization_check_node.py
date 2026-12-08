#!/usr/bin/env python3
"""LIMO-side, READ-ONLY localization quality monitor for the map_002 localization configuration (publishes only a std_msgs/String JSON
on /limo_rmf/localization_check at 1 Hz; never publishes motion, pose or map).

Inputs: /scan_slam, /map (the saved map from static_map_publisher.py), /amcl_pose (covariance), TF map -> base_footprint.
Output fields: verdict GOOD/WARN/BAD/NO_DATA, scan_score (fraction of scan end points within tol of an occupied cell of the SAVED map),
cov_xy/cov_yaw (AMCL), pose, pose_jump_m (since the previous tick), map_sha12 (hash of the /map content actually received), scan_frame.
Use: watch it in the terminal; confirm_localization.py is still the operator's decision. Thresholds NOT validated on the real robot."""
import argparse
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, '..'))
import numpy as np                                                    # noqa: E402
import scan_consistency as sc                                         # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--scan-topic', default='/scan_slam'); ap.add_argument('--expect-content-sha256', default='')
    ap.add_argument('--sensor-frame', default='', help='frame of the scan; default = the scan message frame_id')
    a, ros_args = ap.parse_known_args(argv)
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
    from nav_msgs.msg import OccupancyGrid
    from sensor_msgs.msg import LaserScan
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from std_msgs.msg import String
    import tf2_ros
    from limo_rmf_real import map_identity as mi

    class N(Node):
        def __init__(s):
            super().__init__('localization_check')
            s.grid = None; s.dist = None; s.map_hash = None; s.scan = None; s.cov = (None, None); s.last_pose = None
            s.tfb = tf2_ros.Buffer(); s.tfl = tf2_ros.TransformListener(s.tfb, s)
            s.create_subscription(OccupancyGrid, '/map', s.on_map, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
            s.create_subscription(LaserScan, a.scan_topic, lambda m: setattr(s, 'scan', m), qos_profile_sensor_data)
            s.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', s.on_amcl, 10)
            s.pub = s.create_publisher(String, '/limo_rmf/localization_check', 5)
            s.create_timer(1.0, s.tick)

        def on_map(s, m):
            d = np.array(m.data, np.int8).reshape(m.info.height, m.info.width)[::-1, :]
            canon = np.full(d.shape, 128, np.uint8); canon[d == 0] = 255; canon[d == 100] = 0
            s.map_hash = mi.content_sha256(canon)
            s.grid = (m.info.resolution, (m.info.origin.position.x, m.info.origin.position.y))
            s.dist = sc.occupied_distance_m(canon, m.info.resolution)

        def on_amcl(s, m):
            c = m.pose.covariance; s.cov = (c[0] + c[7], c[35])

        def tick(s):
            out = {'verdict': 'NO_DATA'}
            try:
                if s.dist is None or s.scan is None:
                    out['reason'] = 'no map or scan yet'
                else:
                    frame = a.sensor_frame or s.scan.header.frame_id
                    t = s.tfb.lookup_transform('map', frame, rclpy.time.Time())
                    q = t.transform.rotation; yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                    pose = (t.transform.translation.x, t.transform.translation.y, yaw)
                    r = sc.score_scan(s.dist, s.grid[0], s.grid[1], pose, s.scan.ranges, s.scan.angle_min, s.scan.angle_increment,
                                      s.scan.range_min, s.scan.range_max)
                    jump = 0.0 if s.last_pose is None else math.hypot(pose[0] - s.last_pose[0], pose[1] - s.last_pose[1])
                    s.last_pose = pose
                    v = sc.verdict(r['score'], s.cov[0], s.cov[1], r['n_used'])
                    if a.expect_content_sha256 and s.map_hash != a.expect_content_sha256:
                        v = 'BAD'; out['map_mismatch'] = True
                    out.update(verdict=v, scan_score=round(r['score'], 3), n_used=r['n_used'], cov_xy=s.cov[0], cov_yaw=s.cov[1],
                               pose=[round(pose[0], 3), round(pose[1], 3), round(yaw, 3)], pose_jump_m=round(jump, 3),
                               map_sha12=(s.map_hash or '')[:12], scan_frame=frame)
            except Exception as e:                                # TF not yet available (AMCL publishes map->odom only after the initial pose)
                out['reason'] = f'{type(e).__name__}: {str(e)[:80]}'
            s.pub.publish(String(data=json.dumps(out)))
            s.get_logger().info(json.dumps(out))

    rclpy.init(args=ros_args)
    n = N()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
