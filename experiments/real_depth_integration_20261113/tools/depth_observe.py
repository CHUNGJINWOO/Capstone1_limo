#!/usr/bin/env python3
"""READ-ONLY Depth observation node for the real LIMO (subscribers + TF listener only).

It never publishes, never calls a service/action, and cannot move the robot. Run it while the stack is up with
`--depth true` in the MOTOR-LOCKED mode (no --drive) and the robot stationary. It records what the DaBai chain
actually produced: floor-plane/extrinsic check, marked obstacle points, clusters (operator-hint classes), the
Nav2 local/global costmap cells ahead, and the 2D LiDAR range in the same forward corridor.

Usage (LIMO terminal, same ROS_DOMAIN_ID=77 / ROS_LOCALHOST_ONLY=1 as the stack):
  python3 depth_observe.py --seconds 20 --label empty_floor
  python3 depth_observe.py --seconds 20 --label chair_leg_050 --tape 0.50 --front-edge 0.16
`--tape` = tape-measured distance from the robot's FRONT EDGE to the object face; `--front-edge` = measured distance
from the base_footprint origin to the robot's front edge. Sensor numbers are measured from base_footprint, so the
expected sensor reading is tape + front-edge. Both must be measured by a person; nothing here assumes them.
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import depth_analysis as da


def rot_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Observer(Node):
    def __init__(self, a):
        super().__init__('depth_observer_readonly')
        self.a = a
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.raw = self.marked = self.scan = self.status = None
        self.costmaps = {}
        self.create_subscription(PointCloud2, '/camera/depth/points', lambda m: setattr(self, 'raw', m), qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/depth_obstacles/points', lambda m: setattr(self, 'marked', m), qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.create_subscription(String, '/auto_mapping/depth_status', self.on_status, 10)
        cq = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
        for name, topic in (('local', '/local_costmap/costmap'), ('global', '/global_costmap/costmap')):
            self.create_subscription(OccupancyGrid, topic, (lambda m, n=name: self.costmaps.__setitem__(n, m)), cq)
        self.rows = []

    def on_status(self, m):
        try:
            self.status = json.loads(m.data)
        except Exception:
            self.status = {'state': 'unparsable'}

    def body_points(self, cloud, stride):
        if cloud is None:
            return None, 'no cloud'
        try:
            t = self.tf.lookup_transform('base_footprint', cloud.header.frame_id, rclpy.time.Time())
        except Exception as e:
            return None, f'tf: {type(e).__name__}'
        raw = point_cloud2.read_points(cloud, field_names=('x', 'y', 'z'), skip_nans=False)
        pts = np.column_stack([raw[k].ravel() for k in ('x', 'y', 'z')])[::stride].astype(np.float64)
        pts = pts[np.isfinite(pts).all(axis=1)]
        r = rot_matrix(t.transform.rotation)
        tr = t.transform.translation
        return pts @ r.T + np.array([tr.x, tr.y, tr.z]), None

    def lidar_forward(self, half_width=0.25):
        if self.scan is None:
            return None
        s = self.scan
        ang = s.angle_min + np.arange(len(s.ranges)) * s.angle_increment
        rng = np.asarray(s.ranges, dtype=float)
        ok = np.isfinite(rng) & (rng >= s.range_min) & (rng <= s.range_max)
        try:
            t = self.tf.lookup_transform('base_footprint', s.header.frame_id, rclpy.time.Time())
        except Exception:
            return None
        xy = np.c_[rng[ok] * np.cos(ang[ok]), rng[ok] * np.sin(ang[ok]), np.zeros(ok.sum())]
        r = rot_matrix(t.transform.rotation)
        tr = t.transform.translation
        body = xy @ r.T + np.array([tr.x, tr.y, tr.z])
        # x_min 0.15: ignore returns from the robot's own body behind/near the LiDAR axis (seen as x~0.02 on 2026-11-13)
        return da.forward_sector_min(body, half_width, 0.15, 6.0)

    def costmap_forward(self, name, half_width=0.25):
        m = self.costmaps.get(name)
        if m is None:
            return None
        try:
            t = self.tf.lookup_transform(m.header.frame_id, 'base_footprint', rclpy.time.Time())
        except Exception:
            return None
        i = m.info
        args = (m.data, i.width, i.height, i.resolution, i.origin.position.x, i.origin.position.y,
                t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))
        return {'lethal': da.costmap_forward_min(*args, threshold=99, half_width=half_width),
                'inflated_or_lethal': da.costmap_forward_min(*args, threshold=50, half_width=half_width)}

    def sample(self):
        row = {'t': time.time(), 'depth_status': self.status}
        raw, err = self.body_points(self.raw, self.a.stride * 2)
        row['raw_error'] = err
        if raw is not None:
            row['raw_points'] = int(len(raw))
            row['floor_fit'] = da.fit_floor_plane(raw)
        marked, err = self.body_points(self.marked, 1)
        row['marked_error'] = err
        if marked is not None:
            row['marked_points'] = int(len(marked))
            row['marked_hist'] = da.histogram(marked)
            row['marked_forward_min_x'] = da.forward_sector_min(marked, 0.25, 0.0, 3.0)
            sel = marked[(np.abs(marked[:, 1]) <= 0.25) & (marked[:, 0] >= 0.0) & (marked[:, 0] <= 3.0)]
            row['marked_forward_p10_x'] = float(np.percentile(sel[:, 0], 10)) if len(sel) >= 20 else None
            row['marked_forward_median_x'] = float(np.median(sel[:, 0])) if len(sel) >= 20 else None
            row['clusters'] = [dict(c, cls=da.classify(c)) for c in da.cluster_grid(marked)][:12]
        row['lidar_forward_min_x'] = self.lidar_forward()
        row['costmap_local'] = self.costmap_forward('local')
        row['costmap_global'] = self.costmap_forward('global')
        self.rows.append(row)
        return row


def summarize(rows, a):
    def vals(f):
        v = [f(r) for r in rows]
        return [x for x in v if isinstance(x, (int, float))]

    def stat(v):
        return {'n': len(v), 'median': float(np.median(v)), 'min': float(np.min(v)), 'max': float(np.max(v))} if v else None

    s = {'label': a.label, 'seconds': a.seconds, 'samples': len(rows),
         'depth_status_codes': sorted({(r['depth_status'] or {}).get('code', 'NO_STATUS') for r in rows}),
         'floor_c_m (should be ~0)': stat(vals(lambda r: (r.get('floor_fit') or {}).get('c'))),
         'floor_pitch_deg (should be ~0)': stat(vals(lambda r: (r.get('floor_fit') or {}).get('pitch_deg'))),
         'floor_z_at_1m_m (should be ~0)': stat(vals(lambda r: (r.get('floor_fit') or {}).get('z_at_1m'))),
         'marked_points': stat(vals(lambda r: r.get('marked_points'))),
         'marked_forward_min_x_m': stat(vals(lambda r: r.get('marked_forward_min_x'))),
         'lidar_forward_min_x_m': stat(vals(lambda r: r.get('lidar_forward_min_x'))),
         'costmap_local_lethal_x_m': stat(vals(lambda r: (r.get('costmap_local') or {}).get('lethal'))),
         'costmap_local_inflated_x_m': stat(vals(lambda r: (r.get('costmap_local') or {}).get('inflated_or_lethal'))),
         'costmap_global_lethal_x_m': stat(vals(lambda r: (r.get('costmap_global') or {}).get('lethal')))}
    cls = {}
    for r in rows:
        for c in r.get('clusters', []):
            cls[c['cls']] = cls.get(c['cls'], 0) + 1
    s['cluster_class_counts_over_samples (hint only)'] = cls
    last = next((r['clusters'] for r in reversed(rows) if r.get('clusters')), [])
    s['last_clusters'] = last[:8]
    if a.tape is not None:
        if a.front_edge is None:
            s['clearance_note'] = '--tape given without --front-edge: expected sensor reading cannot be computed'
        else:
            exp = a.tape + a.front_edge
            s['expected_sensor_x_m (tape + front_edge)'] = exp
            errs = {}
            for k in ('marked_forward_min_x_m', 'lidar_forward_min_x_m', 'costmap_local_lethal_x_m', 'costmap_local_inflated_x_m'):
                st = s[k]
                errs[k] = None if not st else {'sensor_median': st['median'], 'error_vs_expected_m': st['median'] - exp}
            s['sensor_vs_tape'] = errs
    return s


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--seconds', type=float, default=20.0)
    p.add_argument('--label', default='obs')
    p.add_argument('--tape', type=float, default=None, help='tape distance front edge -> object [m]')
    p.add_argument('--front-edge', type=float, default=None, help='base_footprint -> front edge [m] (measure it)')
    p.add_argument('--stride', type=int, default=4)
    p.add_argument('--out-dir', default=os.path.expanduser('~/.local/state/limo-depth-observe'))
    a = p.parse_args()
    rclpy.init()
    node = Observer(a)
    os.makedirs(a.out_dir, exist_ok=True)
    stamp = time.strftime('%Y%m%d_%H%M%S')
    base = os.path.join(a.out_dir, f'{stamp}_{a.label}')
    end = time.time() + a.seconds
    nxt = time.time() + 1.0
    try:
        while rclpy.ok() and time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.time() >= nxt:
                nxt += 1.0
                row = node.sample()
                ff = row.get('floor_fit') or {}
                print(f"{time.strftime('%H:%M:%S')} status={((row['depth_status'] or {}).get('code'))} raw={row.get('raw_points')} "
                      f"marked={row.get('marked_points')} floor_c={ff.get('c')} pitch={ff.get('pitch_deg')} "
                      f"mark_fwd={row.get('marked_forward_min_x')} lidar_fwd={row.get('lidar_forward_min_x')} "
                      f"lcm={((row.get('costmap_local') or {}).get('lethal'))}", flush=True)
    finally:
        with open(base + '.jsonl', 'w') as f:
            for r in node.rows:
                f.write(json.dumps(r, ensure_ascii=False) + '\n')
        summary = summarize(node.rows, a)
        with open(base + '_summary.json', 'w') as f:
            json.dump(summary, f, ensure_ascii=False, indent=2)
        print('\nSUMMARY ->', base + '_summary.json')
        print(json.dumps(summary, ensure_ascii=False, indent=2))
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
