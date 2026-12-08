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
Output: /collision_monitor/memory_points (sensor QoS), frame odom, 4 points per cell within max_range_m of the robot, z 0.05.

SAFETY-CHAIN FIX 2026-11-13 (experiments/safety_chain_fix_20261113; baseline kept in ../../baseline/nodes):
  * Depth points are transformed with the FULL 3D transform (translation + roll/pitch/yaw) of the cloud frame at the cloud stamp, then projected to x, y.
    The baseline used x, y of the cloud frame with a yaw-only rotation, which is wrong for an optical frame (z forward): every Depth obstacle collapsed to
    0..0.2 m in front of the robot. The camera position and the robot heading used for the release test also come from TF (no depth_frame_x constant).
  * If any required transform is missing at the stamp the cloud is dropped after retry_s (no guessed pose); the drop is counted and reported.
  * /collision_monitor/memory_status (std_msgs/String JSON, 20 Hz): state OK|BLOCKING, reason, ages of the last processed scan / Depth cloud, drop counters.
    The Safety Gate uses it as heartbeat and health input: the BLOCKING point trick below is kept as a second layer only, it is not the fault handling."""

POLICY_V2_NOTES = """MEMORY POLICY v2 2026-11-14 (fixed2; the 2026-11-13 version is kept unchanged in ../../fixed/nodes). Reason: Office Gazebo deadlock analysis
(docs/DEADLOCK_ANALYSIS.md): remembered Depth cells of a real low obstacle drifted 4..11 cm towards the robot with the F4 odometry error and ended on
the Collision Monitor footprint boundary, where the monitor zeroes every command; nothing could release them (Depth blind band) and Nav2 did not know them.
  * Confirmation: a cell seen fewer than min_hits_* times and not re-observed for unconfirmed_ttl_s is dropped (single-frame noise). Confirmed cells are
    never dropped by time alone.
  * Points inside the robot's own body rectangle at marking time are ignored (self-observation).
  * Every cell keeps: first/last observation time, hit count, odometry travel since the last observation (drift exposure).
  * Cells near the robot are classified in the status message (LIVE / BLIND_HELD / IN_VIEW_PENDING / BODY_OVERLAP) with the reason they are kept and
    the condition under which they can be released. Nothing is released because of elapsed time or because it lies inside the footprint.
  * Operator release: /collision_monitor/clear_memory_near (std_srvs/Trigger) removes only NON-LIVE cells within block_radius_m. It is the explicit
    "an operator looked and the space is free" path; it is never called automatically by this node.
  * publish_in_base_frame: the remembered points are published in base_footprint (transformed here with the latest odom TF) so that the Collision
    Monitor needs no odom TF lookup for this source (its output otherwise waits for the lagging 10 Hz odom TF on every command).
  * approach_footprint_topic: publishes the intended approach footprint (rectangle from the monitor yaml) as PolygonStamped in base_footprint. The
    Humble monitor ignores `points` for approach polygons and would otherwise use the Nav2 costmap circle."""

A1_NOTES = """A1 2026-11-15 (fixed3 = fixed2 + this diagnostic only; fixed2 is kept unchanged in ../../fixed2/nodes). Reason: in the Office chair-leg runs
(office04 chair_legs_rep1/rep2) one PUBLISHED memory point lay inside the approach footprint for ~67 s and the Collision Monitor zeroed every command,
while the status said near.in_approach_footprint = 0 and had no blocked_by_memory: classify() tests the CELL CENTRE, the monitor counts the 4 published points.
  * New status key `memory_block_points` (only in state OK; absent = not evaluated). It is computed from EXACTLY the point list published on output_topic in
    the same tick (same pose, same frame), tested against the same approach polygon this node publishes on approach_footprint_topic.
  * Existing keys (near.*, blocked_by_memory, ...) keep their meaning and values: blocked_by_memory stays cell-centre based (the harness P tests use it).
  * Memory points only: the monitor also counts live LiDAR/Depth points, so its count can only be >= the reported one.
  * Rule fields mirror the installed Humble 1.1.20 binary with diag_monitor_max_points (= FootprintApproach/StopZone max_points in the monitor yaml, 1):
    approach pre-check `points >= max_points` (all commands zeroed), StopZone `points > max_points`. This node does NOT read the monitor yaml.
  * Nothing here changes marking, release, TTL/min_hits, the published point set, the footprint topic, timers or the Gate inputs (stamp/state/reason/
    depth_proc_age_s). Any exception in the diagnostic is caught and reported as memory_block_points.error (a crash would stop the heartbeat -> Gate FAILSAFE)."""
import json
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from std_srvs.srv import Trigger
from geometry_msgs.msg import PolygonStamped, Point32
import tf2_ros

RES = 0.05


def yaw_of(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def rot_of(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]], dtype=np.float64)


class ObstacleMemory(Node):
    def __init__(self):
        super().__init__('obstacle_memory')
        for k, v in (('scan_topic', '/scan_slam'), ('depth_topic', '/depth_obstacles/points'), ('output_topic', '/collision_monitor/memory_points'), ('odom_frame', 'odom'),
                     ('base_frame', 'base_footprint'), ('max_range_m', 1.2), ('keep_range_m', 3.5), ('n_free_scan', 5), ('n_free_depth', 3), ('stale_s', 1.0), ('retry_s', 0.4), ('health_s', 0.6), ('boot_grace_s', 3.0),
                     ('max_cells', 4000), ('free_margin_m', 0.06), ('depth_min_m', 0.55), ('depth_max_m', 2.8), ('depth_hfov_deg', 60.0), ('depth_frame_x', 0.084), ('rate_hz', 20.0),
                     ('status_topic', '/collision_monitor/memory_status'), ('depth_z_min_m', -0.10), ('depth_z_max_m', 1.00),
                     ('min_hits_scan', 2), ('min_hits_depth', 3), ('unconfirmed_ttl_s', 1.0), ('block_radius_m', 0.35), ('publish_in_base_frame', False), ('approach_footprint_topic', ''),
                     ('approach_footprint_points', [0.19, 0.14, 0.19, -0.14, -0.19, -0.14, -0.19, 0.14]), ('body_rect', [-0.163, 0.161, -0.11, 0.11]), ('laser_frame_x', 0.103),
                     ('diag_monitor_max_points', 1), ('diag_boundary_band_m', 0.005)):          # A1 diagnostic only (see A1_NOTES)
            self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value
        self.p = {k: g(k) for k in ('max_range_m', 'keep_range_m', 'n_free_scan', 'n_free_depth', 'stale_s', 'retry_s', 'health_s', 'boot_grace_s', 'max_cells', 'free_margin_m', 'depth_min_m', 'depth_max_m', 'depth_hfov_deg', 'depth_frame_x', 'depth_z_min_m', 'depth_z_max_m', 'min_hits_scan', 'min_hits_depth', 'unconfirmed_ttl_s', 'block_radius_m', 'laser_frame_x')}
        self.odom, self.base = g('odom_frame'), g('base_frame'); self.cells = {}          # (i, j) -> dict(src, free)
        self.scan_t = 0.0; self.t_boot = self.get_clock().now().nanoseconds * 1e-9; self.pend_scan = []; self.pend_depth = []
        self.tfb = tf2_ros.Buffer(); self.tfl = tf2_ros.TransformListener(self.tfb, self)
        self.create_subscription(LaserScan, g('scan_topic'), self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, g('depth_topic'), self.on_depth, qos_profile_sensor_data)
        self.pub = self.create_publisher(PointCloud2, g('output_topic'), qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, g('status_topic'), 10)
        self.in_base = bool(g('publish_in_base_frame')); self.body = [float(v) for v in g('body_rect')]; fp = [float(v) for v in g('approach_footprint_points')]
        self.fp_poly = [(fp[i], fp[i + 1]) for i in range(0, len(fp) - 1, 2)]; self.fp_pub = None
        self.diag_mp = int(g('diag_monitor_max_points')); self.diag_band = float(g('diag_boundary_band_m'))
        if str(g('approach_footprint_topic')):
            self.fp_pub = self.create_publisher(PolygonStamped, str(g('approach_footprint_topic')), 10); self.create_timer(0.2, self.pub_footprint)
        self.create_service(Trigger, '/collision_monitor/clear_memory_near', self.on_operator_clear)
        self.travel = 0.0; self.prev_base = None; self.pose_jumps = 0; self.noise_dropped = 0; self.self_ignored = 0; self.operator_cleared = 0; self.range_min = 0.12
        self.depth_t = 0.0; self.depth_frame = ''; self.scan_drop = 0; self.depth_drop = 0; self.scan_n = 0; self.depth_n = 0; self.last_scan_stamp = 0.0; self.last_depth_stamp = 0.0
        self.create_timer(1.0 / float(g('rate_hz')), self.tick)

    def tf(self, frame, stamp):
        try:
            t = self.tfb.lookup_transform(self.odom, frame, stamp)
        except Exception:
            return None
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    def tf3(self, frame, stamp):
        """full transform odom <- frame at stamp: (R 3x3, t 3) or None. Never falls back to another time."""
        try:
            t = self.tfb.lookup_transform(self.odom, frame, stamp)
        except Exception:
            return None
        tr = t.transform.translation; v = np.array([tr.x, tr.y, tr.z], dtype=np.float64); R = rot_of(t.transform.rotation)
        return (R, v) if np.isfinite(v).all() and np.isfinite(R).all() else None

    def on_scan(self, m):
        self.pend_scan = (self.pend_scan + [(m, self.get_clock().now().nanoseconds * 1e-9)])[-5:]

    def on_depth(self, m):
        self.pend_depth = (self.pend_depth + [(m, self.get_clock().now().nanoseconds * 1e-9)])[-3:]

    def drain(self):
        """TF at the exact message stamp is often not available yet (odom TF lags the sensor by tens of ms): retry for up to retry_s, then drop (never use a guessed pose)"""
        now = self.get_clock().now().nanoseconds * 1e-9; rs = self.p['retry_s']
        keep = []
        for m, t_in in self.pend_scan:
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if st <= self.last_scan_stamp: self.scan_drop += 1; continue             # repeated / out-of-order stamp is not new evidence
            pose = self.tf(m.header.frame_id, rclpy.time.Time.from_msg(m.header.stamp))
            if pose is not None: self.last_scan_stamp = st; self.proc_scan(m, pose)
            elif now - t_in < rs: keep.append((m, t_in))
            else: self.scan_drop += 1
        self.pend_scan = keep; keep = []
        for m, t_in in self.pend_depth:
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if st <= self.last_depth_stamp: self.depth_drop += 1; continue
            stamp = rclpy.time.Time.from_msg(m.header.stamp)
            T = self.tf3(m.header.frame_id, stamp) if m.header.frame_id else None          # cloud frame (e.g. camera_color_optical_frame) -> odom, full 3D
            base = self.tf(self.base, stamp) if T is not None else None                    # robot heading at the same stamp (for the FOV test)
            if T is not None and base is not None: self.last_depth_stamp = st; self.proc_depth(m, T, base)
            elif now - t_in < rs: keep.append((m, t_in))
            else: self.depth_drop += 1
        self.pend_depth = keep

    def proc_scan(self, m, pose):
        self.scan_t = self.get_clock().now().nanoseconds * 1e-9; self.scan_n += 1
        ox, oy, oyaw = pose; r = np.asarray(m.ranges, dtype=np.float64); n = r.size; ang = oyaw + m.angle_min + np.arange(n) * m.angle_increment
        ok = np.isfinite(r) & (r >= m.range_min) & (r < m.range_max * 0.98)
        hit_cells = set(zip(np.round((ox + r[ok] * np.cos(ang[ok])) / RES).astype(int).tolist(), np.round((oy + r[ok] * np.sin(ang[ok])) / RES).astype(int).tolist()))
        hit_cells = self.drop_self(hit_cells, m.header.stamp); self.range_min = float(m.range_min)
        for c in hit_cells:                                        # mark / refresh (a scan hit never downgrades a depth cell's source)
            e = self.cells.get(c)
            if e is None: self.cells[c] = dict(src='scan', free=0, hits=1, t_first=self.scan_t, t_hit=self.scan_t, travel=self.travel)
            elif e['src'] == 'scan': e['free'] = 0; e['hits'] += 1; e['t_hit'] = self.scan_t; e['travel'] = self.travel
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

    def proc_depth(self, m, T, base):
        R, tv = T; _, _, oyaw = base
        self.depth_t = self.get_clock().now().nanoseconds * 1e-9; self.depth_n += 1; self.depth_frame = m.header.frame_id
        raw = point_cloud2.read_points(m, field_names=('x', 'y', 'z'), skip_nans=True)
        pts = np.array([(p[0], p[1], p[2]) for p in raw], dtype=np.float64).reshape(-1, 3)
        pts = pts[np.isfinite(pts).all(axis=1) & (np.linalg.norm(pts, axis=1) < 4.0)]
        world = pts @ R.T + tv                                                        # full 3D transform into odom, THEN take the horizontal plane
        world = world[(world[:, 2] >= self.p['depth_z_min_m']) & (world[:, 2] <= self.p['depth_z_max_m'])]   # odom z = height above base_footprint; rejects points a wrong TF would put underground / overhead
        wx, wy = world[:, 0], world[:, 1]
        hit_cells = set(zip(np.round(wx / RES).astype(int).tolist(), np.round(wy / RES).astype(int).tolist()))
        hit_cells = self.drop_self(hit_cells, m.header.stamp)
        for cc in hit_cells:
            e = self.cells.get(cc)
            if e is None: self.cells[cc] = dict(src='depth', free=0, hits=1, t_first=self.depth_t, t_hit=self.depth_t, travel=self.travel)
            elif e['src'] == 'depth': e['free'] = 0; e['hits'] += 1; e['t_hit'] = self.depth_t; e['travel'] = self.travel
        cam_x, cam_y = float(tv[0]), float(tv[1]); half_fov = math.radians(self.p['depth_hfov_deg']) / 2     # camera origin from TF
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

    def in_body(self, fx, fy, grow=0.0):
        b = self.body; return (b[0] - grow) <= fx <= (b[1] + grow) and (b[2] - grow) <= fy <= (b[3] + grow)

    def drop_self(self, hit_cells, stamp):
        """ignore marks that fall inside the robot's own body (+2 cm) at the observation time: the robot cannot observe an obstacle where it is itself"""
        base = self.tf(self.base, rclpy.time.Time.from_msg(stamp))
        if base is None: return hit_cells
        bx, by, yaw = base; c, s = math.cos(yaw), math.sin(yaw); out = set()
        for cc in hit_cells:
            dx, dy = cc[0] * RES - bx, cc[1] * RES - by
            if self.in_body(dx * c + dy * s, -dx * s + dy * c, 0.02): self.self_ignored += 1
            else: out.add(cc)
        return out

    def pub_footprint(self):
        m = PolygonStamped(); m.header.frame_id = self.base; m.header.stamp = self.get_clock().now().to_msg()
        m.polygon.points = [Point32(x=float(x), y=float(y), z=0.0) for x, y in self.fp_poly]; self.fp_pub.publish(m)

    def in_footprint(self, fx, fy):
        inside = False; n = len(self.fp_poly)
        for i in range(n):
            (x1, y1), (x2, y2) = self.fp_poly[i], self.fp_poly[(i + 1) % n]
            if (y1 > fy) != (y2 > fy) and fx < (x2 - x1) * (fy - y1) / (y2 - y1) + x1: inside = not inside
        return inside

    def fp_test_vec(self, P):
        """A1 diagnostic, vectorised: for base-frame points P (N x 2) -> (inside[N] with the SAME crossing rule and float64 arithmetic as in_footprint(),
        unsigned distance[N] to the nearest polygon edge)"""
        x, y = P[:, 0], P[:, 1]; inside = np.zeros(len(P), dtype=bool); dist = np.full(len(P), np.inf); n = len(self.fp_poly)
        with np.errstate(divide='ignore', invalid='ignore'):
            for i in range(n):
                (x1, y1), (x2, y2) = self.fp_poly[i], self.fp_poly[(i + 1) % n]
                cross = (y1 > y) != (y2 > y); inside ^= cross & (x < (x2 - x1) * (y - y1) / np.where(cross, y2 - y1, 1.0) + x1)
                ex, ey = x2 - x1, y2 - y1; L2 = ex * ex + ey * ey
                u = np.zeros(len(P)) if L2 == 0.0 else np.clip(((x - x1) * ex + (y - y1) * ey) / L2, 0.0, 1.0)
                dist = np.minimum(dist, np.hypot(x - (x1 + u * ex), y - (y1 + u * ey)))
        return inside, dist

    def a1_points_diag(self, sel, pts, frame, stamp, base, now):
        """A1: blocking evidence computed from EXACTLY the points published in this tick (see A1_NOTES). Read-only: never changes cells or pts; never raises."""
        t_start = time.perf_counter()
        try:
            bx, by, byaw = base; cs, sn = math.cos(byaw), math.sin(byaw)
            # the cloud carries FLOAT32 x/y: test what the monitor actually receives (float32-rounded), not the float64 values computed above
            Q = np.asarray(pts, dtype=np.float64).reshape(-1, 3)[:, :2].astype(np.float32).astype(np.float64) if sel else np.zeros((0, 2))   # no cells: only the far sentinel
            if frame == self.base or not sel: P = Q
            else: P = np.stack([(Q[:, 0] - bx) * cs + (Q[:, 1] - by) * sn, -(Q[:, 0] - bx) * sn + (Q[:, 1] - by) * cs], axis=1)   # odom -> base with the same pose
            pb = P; ins, dd = self.fp_test_vec(P)
            n_in = int(ins.sum()); n_band = int((dd <= self.diag_band).sum())
            deepest = float(dd[ins].max()) if n_in else None; gap = float(dd[~ins].min()) if n_in < len(P) else None; per = {}
            for k in np.nonzero(ins)[0].tolist(): c = sel[k // 4]; per[c] = per.get(c, 0) + 1   # 4 points per selected cell, in publication order
            cells = []
            for c, k in sorted(per.items(), key=lambda kv: -kv[1])[:5]:
                e = self.cells.get(c)
                if e is None: continue
                cl = self.classify(c, e, base, now)
                cells.append(dict(cell_odom=[round(c[0] * RES, 3), round(c[1] * RES, 3)], src=e['src'], cls=cl['cls'], points_inside=k, centre_inside=cl['in_approach_footprint'],
                                  centre_base_xy=cl['base_xy'], hits=e['hits'], age_s=cl['age_s'], resume_condition=cl['resume']))
            mp = self.diag_mp
            return dict(basis='published_points', frame=frame, stamp=round(stamp, 3), footprint='approach_footprint_points (polygon published on approach_footprint_topic)',
                        points_total=len(pb), points_in_approach_footprint=n_in, cells_with_points_inside=len(per), cells_centre_inside=sum(1 for x in cells if x['centre_inside']),
                        points_within_boundary_band=n_band, boundary_band_m=self.diag_band,
                        max_depth_inside_m=None if deepest is None else round(deepest, 4), min_gap_outside_m=None if gap is None else round(gap, 4),
                        monitor_max_points_assumed=mp, approach_precheck_met_by_memory=bool(n_in >= mp), stopzone_rule_met_by_memory_if_same_polygon=bool(n_in > mp),
                        scope='memory points only; the monitor also counts live LiDAR/Depth points, so its count is >= points_in_approach_footprint',
                        blocking_cells=cells, compute_ms=round((time.perf_counter() - t_start) * 1000.0, 3))
        except Exception as exc:                                          # diagnostic failure must not stop the heartbeat
            return dict(basis='published_points', error=f'{type(exc).__name__}: {exc}'[:160], compute_ms=round((time.perf_counter() - t_start) * 1000.0, 3))

    def classify(self, c, e, base, now):
        """why a cell near the robot is still remembered and what would release it (no cell is released here)"""
        bx, by, yaw = base; cs, sn = math.cos(yaw), math.sin(yaw); dx, dy = c[0] * RES - bx, c[1] * RES - by; fx, fy = dx * cs + dy * sn, -dx * sn + dy * cs
        age = now - e['t_hit']
        if self.in_body(fx, fy, -0.02):
            cls, why, resume = 'BODY_OVERLAP', 'the cell lies inside the robot body: odometry/TF error since the last observation, or contact', 'operator inspection, then /collision_monitor/clear_memory_near'
        elif age <= 1.0:
            cls, why, resume = 'LIVE', 'the obstacle is being observed now', 'the obstacle moves away / Nav2 replans around it'
        elif e['src'] == 'scan':
            d = math.hypot(fx - self.p['laser_frame_x'], fy)
            if d < self.range_min + self.p['free_margin_m']: cls, why, resume = 'BLIND_HELD', f'inside the LiDAR blind band ({d:.2f} m from the laser)', 'LiDAR sees the cell free from farther than range_min+margin, or operator release'
            else: cls, why, resume = 'IN_VIEW_PENDING', f'in LiDAR view, free count {e["free"]}/{self.p["n_free_scan"]} (a ray still returns at/near the cell)', 'n_free_scan consecutive scans whose rays pass beyond the cell'
        else:
            cam_x = float(self.p['depth_frame_x']); d = math.hypot(fx - cam_x, fy); rel = math.atan2(fy, fx - cam_x)
            if d < self.p['depth_min_m']: cls, why, resume = 'BLIND_HELD', f'inside the Depth blind band ({d:.2f} m from the camera < {self.p["depth_min_m"]})', 'Depth sees the cell free from >= depth_min_m inside the FOV, or operator release'
            elif abs(rel) > math.radians(self.p['depth_hfov_deg']) / 2: cls, why, resume = 'BLIND_HELD', f'outside the Depth FOV (bearing {math.degrees(rel):.0f} deg)', 'the camera looks at the cell again and sees it free, or operator release'
            else: cls, why, resume = 'IN_VIEW_PENDING', f'in Depth view, free count {e["free"]}/{self.p["n_free_depth"]}', 'n_free_depth consecutive Depth frames without a point there'
        return dict(cls=cls, why=why, resume=resume, src=e['src'], base_xy=[round(fx, 3), round(fy, 3)], dist=round(math.hypot(fx, fy), 3), age_s=round(age, 1), hits=e['hits'],
                    travel_since_hit_m=round(self.travel - e['travel'], 3), in_approach_footprint=bool(self.in_footprint(fx, fy)))

    def on_operator_clear(self, req, resp):
        base = self.tf(self.base, rclpy.time.Time()); now = self.get_clock().now().nanoseconds * 1e-9
        if base is None:
            resp.success = False; resp.message = 'base TF unavailable: nothing cleared'; return resp
        gone = [c for c, e in self.cells.items() if math.hypot(c[0] * RES - base[0], c[1] * RES - base[1]) <= self.p['block_radius_m'] and now - e['t_hit'] > 1.0]
        for c in gone: del self.cells[c]
        self.operator_cleared += len(gone); resp.success = True
        resp.message = f'operator release: {len(gone)} non-live remembered cells within {self.p["block_radius_m"]} m removed; cells observed in the last second were kept'
        self.get_logger().warn('[OPERATOR MEMORY RELEASE] ' + resp.message); return resp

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

    def status(self, state, reason, now, base=None, a1=None):
        age = lambda t: None if t == 0.0 else round(now - t, 3)
        d = {'state': state, 'reason': reason, 'stamp': round(now, 3), 'scan_proc_age_s': age(self.scan_t), 'depth_proc_age_s': age(self.depth_t), 'depth_frame': self.depth_frame,
             'scan_processed': self.scan_n, 'depth_processed': self.depth_n, 'scan_dropped': self.scan_drop, 'depth_dropped': self.depth_drop, 'cells': len(self.cells),
             'depth_cells': sum(1 for e in self.cells.values() if e['src'] == 'depth'), 'policy': 'v2', 'noise_dropped': self.noise_dropped, 'self_ignored': self.self_ignored,
             'pose_jumps': self.pose_jumps, 'operator_cleared': self.operator_cleared, 'odom_travel_m': round(self.travel, 2)}
        if base is not None:
            near = [self.classify(c, e, base, now) for c, e in self.cells.items() if math.hypot(c[0] * RES - base[0], c[1] * RES - base[1]) <= self.p['block_radius_m']]
            blk = [n for n in near if n['in_approach_footprint']]; cnt = {}
            for n in near: cnt[n['cls']] = cnt.get(n['cls'], 0) + 1
            d['near'] = {'n': len(near), 'by_class': cnt, 'in_approach_footprint': len(blk), 'nearest_m': min((n['dist'] for n in near), default=None),
                         'max_travel_since_hit_m': max((n['travel_since_hit_m'] for n in near), default=0.0)}
            if blk:
                w = sorted(blk, key=lambda n: (n['cls'] == 'LIVE', n['dist']))[0]      # report a non-live blocker first: it is the one that needs a decision
                d['blocked_by_memory'] = {'cells': len(blk), 'by_class': {k: sum(1 for n in blk if n['cls'] == k) for k in {n['cls'] for n in blk}}, 'example': w, 'resume_condition': w['resume']}
        if a1 is not None: d['memory_block_points'] = a1                 # A1: appended last, existing keys unchanged
        self.status_pub.publish(String(data=json.dumps(d)))

    def tick(self):
        self.drain()
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.scan_t == 0.0:
            if now - self.t_boot > self.p['boot_grace_s']: self.block(); self.status('BLOCKING', 'NO_SCAN_PROCESSED_SINCE_BOOT', now)
            else: self.status('BLOCKING', 'BOOT', now)
            return
        if now - self.scan_t > self.p['health_s']:
            self.block(); self.status('BLOCKING', 'SCAN_NOT_PROCESSED (stream stale, stamp not advancing or TF missing at the scan stamp)', now); return
        base = self.tf(self.base, rclpy.time.Time())
        if base is None:
            self.block(); self.status('BLOCKING', 'BASE_TF_UNAVAILABLE', now); return
        bx, by, byaw = base; mr = self.p['max_range_m']; h = RES / 4
        if self.prev_base is not None:                                   # drift exposure and pose discontinuities
            step = math.hypot(bx - self.prev_base[0], by - self.prev_base[1]); dyaw = abs((byaw - self.prev_base[2] + math.pi) % (2 * math.pi) - math.pi)
            if step > 0.25 or dyaw > 0.6:
                self.pose_jumps += 1; self.get_logger().warn(f'[POSE JUMP] odom pose jumped {step:.2f} m / {dyaw:.2f} rad between two ticks: remembered cells may be misplaced')
            self.travel += step + 0.2 * dyaw
        self.prev_base = base
        for c in [c for c, e in self.cells.items() if e['hits'] < (self.p['min_hits_scan'] if e['src'] == 'scan' else self.p['min_hits_depth']) and now - e['t_hit'] > self.p['unconfirmed_ttl_s']]:
            del self.cells[c]; self.noise_dropped += 1                    # never confirmed: single-frame noise, not an obstacle that was remembered
        sel = [c for c in self.cells if math.hypot(c[0] * RES - bx, c[1] * RES - by) <= mr]
        from std_msgs.msg import Header
        hdr = Header(); hdr.stamp = self.get_clock().now().to_msg()
        if self.in_base:                                                  # robot frame: the monitor needs no odom TF for this source
            cs, sn = math.cos(byaw), math.sin(byaw); hdr.frame_id = self.base
            pts = [((c[0] * RES + dx - bx) * cs + (c[1] * RES + dy - by) * sn, -(c[0] * RES + dx - bx) * sn + (c[1] * RES + dy - by) * cs, 0.05) for c in sel for dx in (-h, h) for dy in (-h, h)] or [(100.0, 100.0, 5.0)]
        else:
            hdr.frame_id = self.odom
            pts = [(c[0] * RES + dx, c[1] * RES + dy, 0.05) for c in sel for dx in (-h, h) for dy in (-h, h)] or [(100.0, 100.0, 5.0)]
        self.pub.publish(point_cloud2.create_cloud_xyz32(hdr, pts))
        a1 = self.a1_points_diag(sel, pts, hdr.frame_id, hdr.stamp.sec + hdr.stamp.nanosec * 1e-9, base, now)   # A1: after publishing, reads only
        self.status('OK', '', now, base, a1)


def main():
    rclpy.init(); n = ObstacleMemory()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
