#!/usr/bin/env python3
"""PREPARED, NOT RUN. LIMO-side READ-ONLY logger: accumulates /depth_obstacles/points (sensor_msgs/PointCloud2 from the real Depth filter) as 2-D points in
the `map` frame (map_002 frame, i.e. while AMCL localization on the saved map is active and confirmed) and saves an Nx3 .npy for tools/graph_risk_report.py.
Only subscribes; publishes nothing. Needs: static TF chain map->...->cloud frame (AMCL running). Points are ONLY valid while the localization check is GOOD.
  python3 depth_obstacle_logger.py --out depth_points_map002.npy --max-points 200000 --min-z 0.02 --max-z 0.60"""
import argparse
import os
import sys

import numpy as np


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True); ap.add_argument('--topic', default='/depth_obstacles/points'); ap.add_argument('--max-points', type=int, default=200000)
    ap.add_argument('--min-z', type=float, default=0.02); ap.add_argument('--max-z', type=float, default=0.60); ap.add_argument('--decimate', type=int, default=3)
    a, ros_args = ap.parse_known_args(argv)
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    import tf2_ros
    rclpy.init(args=ros_args)

    class L(Node):
        def __init__(s):
            super().__init__('depth_obstacle_logger')
            s.pts = []; s.n = 0; s.tfb = tf2_ros.Buffer(); s.tfl = tf2_ros.TransformListener(s.tfb, s)
            s.create_subscription(PointCloud2, a.topic, s.cb, qos_profile_sensor_data); s.create_timer(10.0, s.save)

        def cb(s, m):
            if s.n >= a.max_points:
                return
            try:
                t = s.tfb.lookup_transform('map', m.header.frame_id, rclpy.time.Time())
            except Exception:
                return
            q = t.transform.rotation; yaw = np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))   # planar (yaw-only) transform
            raw = point_cloud2.read_points_numpy(m, field_names=('x', 'y', 'z'), skip_nans=True)[::a.decimate]
            if len(raw) == 0:
                return
            c, sn = np.cos(yaw), np.sin(yaw)
            x = t.transform.translation.x + c * raw[:, 0] - sn * raw[:, 1]; y = t.transform.translation.y + sn * raw[:, 0] + c * raw[:, 1]
            z = raw[:, 2] + t.transform.translation.z
            keep = (z >= a.min_z) & (z <= a.max_z)
            s.pts.append(np.stack([x[keep], y[keep], z[keep]], 1)); s.n += int(keep.sum())

        def save(s):
            if s.pts:
                np.save(a.out, np.concatenate(s.pts)); s.get_logger().info(f'saved {s.n} points -> {a.out}')
    n = L()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.save(); n.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
