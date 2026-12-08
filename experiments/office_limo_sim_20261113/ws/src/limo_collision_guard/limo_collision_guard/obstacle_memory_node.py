#!/usr/bin/env python3
"""Obstacle MEMORY for the Collision Monitor (EXPERIMENTAL, subscribes only; publishes ONE PointCloud2).

Why not the local costmap: in a Nav2-like costmap every ray that passes a cell clears it, so an obstacle narrower than a 5 cm cell (chair leg) is cleared by its
neighbouring rays and flickers; and LiDAR cannot see below range_min. This node keeps its own per-cell memory with an explicit release policy.

Marking:   LiDAR hit points (source 'scan') and Depth obstacle points (source 'depth') mark cells (odom frame, 0.05 m).
Release:   a remembered cell is released ONLY by evidence of free space from the SAME kind of sensor, never by lack of data:
  * 'scan' cell : N_free consecutive scans in which EVERY ray covering the cell passes beyond it (range >= cell range + margin) and the cell is >= range_min + margin away
  * 'depth' cell: N_free consecutive Depth frames in which the cell is inside the camera FOV and valid range (0.55..2.8 m), no Depth obstacle point lies in/around it,
                  and nothing nearer occludes its bearing
  * a LiDAR 'free' reading never releases a Depth-only (low) obstacle (the LiDAR plane would not see it)
  * cells inside a sensor's blind band (LiDAR < range_min+margin, Depth < 0.55 m or outside the FOV) get no evidence -> stay (fail closed; recovery/operator)
  * no data from a sensor => no evidence from it (cells stay)
  * FAIL CLOSED: if no LiDAR scan could be processed (stream stale, or its TF lookup fails) for `health_s`, the node publishes BLOCKING points inside the monitor's stop zone
    (frame base_footprint, so it needs no other TF) => the Collision Monitor stops the robot. The monitor alone would ignore a stale source / failed TF (fail-open).
    If this node itself dies the monitor keeps working on live LiDAR/Depth (degraded to config B); the Gate watchdog/stale checks stay in force.
  * memory is bounded: cells farther than keep_range_m from the robot are dropped (they are re-marked when seen again), at most max_cells cells
Output: /collision_monitor/memory_points (sensor QoS), frame odom, 4 points per cell within max_range_m of the robot, z 0.05."""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
import tf2_ros

RES = 0.05


def yaw_of(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class ObstacleMemory(Node):
    def __init__(self):
        super().__init__('obstacle_memory')
        for k, v in (('scan_topic', '/scan_slam'), ('depth_topic', '/depth_obstacles/points'), ('output_topic', '/collision_monitor/memory_points'), ('odom_frame', 'odom'),
                     ('base_frame', 'base_footprint'), ('max_range_m', 1.2), ('keep_range_m', 3.5), ('n_free_scan', 5), ('n_free_depth', 3), ('stale_s', 1.0), ('retry_s', 0.4), ('health_s', 0.6), ('boot_grace_s', 3.0),
                     ('max_cells', 4000), ('free_margin_m', 0.06), ('depth_min_m', 0.55), ('depth_max_m', 2.8), ('depth_hfov_deg', 60.0), ('depth_frame_x', 0.084), ('rate_hz', 20.0)):
            self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value
        self.p = {k: g(k) for k in ('max_range_m', 'keep_range_m', 'n_free_scan', 'n_free_depth', 'stale_s', 'retry_s', 'health_s', 'boot_grace_s', 'max_cells', 'free_margin_m', 'depth_min_m', 'depth_max_m', 'depth_hfov_deg', 'depth_frame_x')}
        self.odom, self.base = g('odom_frame'), g('base_frame'); self.cells = {}          # (i, j) -> dict(src, free)
        self.scan_t = 0.0; self.t_boot = self.get_clock().now().nanoseconds * 1e-9; self.pend_scan = []; self.pend_depth = []
        self.tfb = tf2_ros.Buffer(); self.tfl = tf2_ros.TransformListener(self.tfb, self)
        self.create_subscription(LaserScan, g('scan_topic'), self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, g('depth_topic'), self.on_depth, qos_profile_sensor_data)
        self.pub = self.create_publisher(PointCloud2, g('output_topic'), qos_profile_sensor_data)
        self.create_timer(1.0 / float(g('rate_hz')), self.tick)

    def tf(self, frame, stamp):
        try:
            t = self.tfb.lookup_transform(self.odom, frame, stamp)
        except Exception:
            return None
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    def on_scan(self, m):
        self.pend_scan = (self.pend_scan + [(m, self.get_clock().now().nanoseconds * 1e-9)])[-5:]

    def on_depth(self, m):
        self.pend_depth = (self.pend_depth + [(m, self.get_clock().now().nanoseconds * 1e-9)])[-3:]

    def drain(self):
        """TF at the exact message stamp is often not available yet (odom TF lags the sensor by tens of ms): retry for up to retry_s, then drop (never use a guessed pose)"""
        now = self.get_clock().now().nanoseconds * 1e-9; rs = self.p['retry_s']
        keep = []
        for m, t_in in self.pend_scan:
            pose = self.tf(m.header.frame_id, rclpy.time.Time.from_msg(m.header.stamp))
            if pose is not None: self.proc_scan(m, pose)
            elif now - t_in < rs: keep.append((m, t_in))
        self.pend_scan = keep; keep = []
        for m, t_in in self.pend_depth:
            pose = self.tf(m.header.frame_id, rclpy.time.Time.from_msg(m.header.stamp))
            if pose is not None: self.proc_depth(m, pose)
            elif now - t_in < rs: keep.append((m, t_in))
        self.pend_depth = keep

    def proc_scan(self, m, pose):
        self.scan_t = self.get_clock().now().nanoseconds * 1e-9
        ox, oy, oyaw = pose; r = np.asarray(m.ranges, dtype=np.float64); n = r.size; ang = oyaw + m.angle_min + np.arange(n) * m.angle_increment
        ok = np.isfinite(r) & (r >= m.range_min) & (r < m.range_max * 0.98)
        hit_cells = set(zip(np.round((ox + r[ok] * np.cos(ang[ok])) / RES).astype(int).tolist(), np.round((oy + r[ok] * np.sin(ang[ok])) / RES).astype(int).tolist()))
        for c in hit_cells:                                        # mark / refresh (a scan hit never downgrades a depth cell's source)
            e = self.cells.get(c)
            if e is None: self.cells[c] = dict(src='scan', free=0)
            elif e['src'] == 'scan': e['free'] = 0
        mg = self.p['free_margin_m']; rmin = m.range_min + mg; rr = np.where(np.isfinite(r), r, m.range_max)
        for c, e in list(self.cells.items()):
            if e['src'] != 'scan' or c in hit_cells: continue
            cx, cy = c[0] * RES, c[1] * RES; d = math.hypot(cx - ox, cy - oy)
            if d < rmin or d > m.range_max * 0.9: continue                        # blind band / out of range: no evidence
            half = math.atan2(RES * 0.75, d); b = math.atan2(cy - oy, cx - ox)
            idx = np.nonzero(np.abs((ang - b + math.pi) % (2 * math.pi) - math.pi) <= half)[0]
            if idx.size and np.all(rr[idx] >= d + mg): e['free'] += 1
            elif idx.size: e['free'] = 0                                          # something at/near the cell: keep
        for c in [c for c, e in self.cells.items() if e['src'] == 'scan' and e['free'] >= self.p['n_free_scan']]: del self.cells[c]
        self.bound(ox, oy)

    def proc_depth(self, m, pose):
        ox, oy, oyaw = pose
        pts = np.array([(p[0], p[1]) for p in point_cloud2.read_points(m, field_names=('x', 'y', 'z'), skip_nans=True) if abs(p[2]) < 4.0], dtype=np.float64).reshape(-1, 2)
        # points are in the cloud frame: planar yaw-only transform into odom (the depth filter publishes in the camera frame; z ignored)
        c, s = math.cos(oyaw), math.sin(oyaw); wx = ox + pts[:, 0] * c - pts[:, 1] * s; wy = oy + pts[:, 0] * s + pts[:, 1] * c
        hit_cells = set(zip(np.round(wx / RES).astype(int).tolist(), np.round(wy / RES).astype(int).tolist()))
        for cc in hit_cells:
            e = self.cells.get(cc)
            if e is None: self.cells[cc] = dict(src='depth', free=0)
            elif e['src'] == 'depth': e['free'] = 0
        cam_x, cam_y = ox + self.p['depth_frame_x'] * c, oy + self.p['depth_frame_x'] * s; half_fov = math.radians(self.p['depth_hfov_deg']) / 2
        pb = np.arctan2(wy - cam_y, wx - cam_x); pr = np.hypot(wx - cam_x, wy - cam_y)
        for cc, e in list(self.cells.items()):
            if e['src'] != 'depth' or cc in hit_cells: continue
            cx, cy = cc[0] * RES, cc[1] * RES; d = math.hypot(cx - cam_x, cy - cam_y); b = math.atan2(cy - cam_y, cx - cam_x)
            rel = (b - oyaw + math.pi) % (2 * math.pi) - math.pi
            if d < self.p['depth_min_m'] or d > self.p['depth_max_m'] or abs(rel) > half_fov: continue   # blind band / outside FOV: no evidence
            near = np.abs((pb - b + math.pi) % (2 * math.pi) - math.pi) < math.radians(2.0)
            if near.any() and np.min(pr[near]) < d - RES: continue                                      # occluded by something nearer: no evidence
            e['free'] += 1
        for cc in [cc for cc, e in self.cells.items() if e['src'] == 'depth' and e['free'] >= self.p['n_free_depth']]: del self.cells[cc]

    def bound(self, ox, oy):
        far = [c for c in self.cells if math.hypot(c[0] * RES - ox, c[1] * RES - oy) > self.p['keep_range_m']]
        for c in far: del self.cells[c]
        if len(self.cells) > self.p['max_cells']:
            for c in sorted(self.cells, key=lambda c: -math.hypot(c[0] * RES - ox, c[1] * RES - oy))[:len(self.cells) - self.p['max_cells']]: del self.cells[c]

    def block(self):
        """unhealthy: points inside the stop zone in the base frame (identity TF), several so that max_points is exceeded"""
        from std_msgs.msg import Header
        hdr = Header(); hdr.frame_id = self.base; hdr.stamp = self.get_clock().now().to_msg()
        self.pub.publish(point_cloud2.create_cloud_xyz32(hdr, [(0.05, dy, 0.05) for dy in (-0.03, -0.01, 0.01, 0.03)]))

    def tick(self):
        self.drain()
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.scan_t == 0.0:
            if now - self.t_boot > self.p['boot_grace_s']: self.block()
            return
        if now - self.scan_t > self.p['health_s']:
            self.block(); return
        base = self.tf(self.base, rclpy.time.Time())
        if base is None:
            self.block(); return
        bx, by, _ = base; mr = self.p['max_range_m']; h = RES / 4
        pts = [(c[0] * RES + dx, c[1] * RES + dy, 0.05) for c in self.cells if math.hypot(c[0] * RES - bx, c[1] * RES - by) <= mr for dx in (-h, h) for dy in (-h, h)] or [(100.0, 100.0, 5.0)]
        from std_msgs.msg import Header
        hdr = Header(); hdr.frame_id = self.odom; hdr.stamp = self.get_clock().now().to_msg()
        self.pub.publish(point_cloud2.create_cloud_xyz32(hdr, pts))


def main():
    rclpy.init(); n = ObstacleMemory()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
