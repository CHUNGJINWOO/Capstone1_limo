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

V3_NOTES = """V3 CANDIDATE 2026-11-28 (D3 Central 안정화): 원본 의미를 유지하면서 (1) NumPy 필드 추출·벡터화 (2) 최신 프레임 슬롯·max_depth_hz·depth_input_stale_s
(3) Marking 셀 중복 제거 (4) Clearing 을 '유효 반환 기반'으로 분리(clearing_topic) (5) 미확인 셀 TTL 의 센서 단절 중 정지. 센서 단절·프레임 폐기는 free 증거가 아니다."""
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
                     ('clearing_topic', ''), ('max_depth_hz', 5.0), ('depth_input_stale_s', 0.5), ('min_clear_rays', 3), ('ray_window_deg', 2.0), ('unconfirmed_pause_s', 1.0)):
            self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value
        self.p = {k: g(k) for k in ('max_range_m', 'keep_range_m', 'n_free_scan', 'n_free_depth', 'stale_s', 'retry_s', 'health_s', 'boot_grace_s', 'max_cells', 'free_margin_m', 'depth_min_m', 'depth_max_m', 'depth_hfov_deg', 'depth_frame_x', 'depth_z_min_m', 'depth_z_max_m', 'min_hits_scan', 'min_hits_depth', 'unconfirmed_ttl_s', 'block_radius_m', 'laser_frame_x')}
        self.p.update({k: g(k) for k in ('max_depth_hz', 'depth_input_stale_s', 'min_clear_rays', 'ray_window_deg', 'unconfirmed_pause_s')})
        self.clear_topic = str(g('clearing_topic')); self.clearing_enabled = bool(self.clear_topic)
        # [V3] 입력 슬롯/계측 상태. pend_depth 는 '가장 최신 1프레임' 슬롯이다(원본은 3프레임 큐).
        self.clear_cache = {}; self.depth_superseded = 0; self.depth_stale = 0; self.depth_proc_wall = 0.0; self.proc_ms = []
        self.clear_unpaired = 0; self.clear_no_support = 0; self.clear_evidence_cells = 0; self.depth_invalid_pts = 0
        self.odom, self.base = g('odom_frame'), g('base_frame'); self.cells = {}          # (i, j) -> dict(src, free)
        self.scan_t = 0.0; self.t_boot = self.get_clock().now().nanoseconds * 1e-9; self.pend_scan = []; self.pend_depth = []
        self.tfb = tf2_ros.Buffer(); self.tfl = tf2_ros.TransformListener(self.tfb, self)
        self.create_subscription(LaserScan, g('scan_topic'), self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, g('depth_topic'), self.on_depth, qos_profile_sensor_data)
        if self.clearing_enabled: self.create_subscription(PointCloud2, self.clear_topic, self.on_clearing, qos_profile_sensor_data)
        self.pub = self.create_publisher(PointCloud2, g('output_topic'), qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, g('status_topic'), 10)
        self.in_base = bool(g('publish_in_base_frame')); self.body = [float(v) for v in g('body_rect')]; fp = [float(v) for v in g('approach_footprint_points')]
        self.fp_poly = [(fp[i], fp[i + 1]) for i in range(0, len(fp) - 1, 2)]; self.fp_pub = None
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
        # [V3] 최신 프레임 슬롯: 처리가 늦으면 오래된 프레임을 새 프레임으로 '덮어쓴다'. 덮어쓴 프레임은 관측 근거로 쓰이지 않는다(마킹도 free 증거도 아님).
        if self.pend_depth: self.depth_superseded += 1
        self.pend_depth = [(m, self.get_clock().now().nanoseconds * 1e-9)]

    def on_clearing(self, m):
        # [V3] Depth 필터가 marking 과 같은 stamp·frame 으로 내는 '유효 반환(valid return) 전체' 점군. 같은 stamp 의 marking 프레임과 짝지어 free 증거로만 쓴다.
        st = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
        self.clear_cache[st] = m
        for k in sorted(self.clear_cache)[:-4]: del self.clear_cache[k]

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
        # [V3] Depth 슬롯 처리: (1) 같은/과거 stamp 는 새 증거가 아님 (2) 입력 나이(depth_input_stale_s)를 넘은 프레임은 폐기 (3) max_depth_hz 로 처리량 제한
        #      (제한으로 보류된 프레임은 더 새 프레임에 덮어쓰임) (4) TF 가 없으면 retry_s 후 폐기. 폐기·덮어쓰기·보류는 모두 'free 증거 아님'이다.
        keep = []
        if self.pend_depth:
            m, t_in = self.pend_depth[-1]
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if st <= self.last_depth_stamp: self.depth_drop += 1
            elif now - st > self.p['depth_input_stale_s']: self.depth_stale += 1
            elif now - self.depth_proc_wall < 1.0 / self.p['max_depth_hz']: keep.append((m, t_in))
            else:
                stamp = rclpy.time.Time.from_msg(m.header.stamp)
                T = self.tf3(m.header.frame_id, stamp) if m.header.frame_id else None
                base = self.tf(self.base, stamp) if T is not None else None
                cm = self.clear_cache.get(m.header.stamp.sec * 10**9 + m.header.stamp.nanosec) if self.clearing_enabled else None
                # 같은 stamp여도 다른 광학 프레임에 marking 쪽 TF를 적용하지 않는다.
                if cm is not None and cm.header.frame_id != m.header.frame_id:
                    cm = None
                waiting_clear = self.clearing_enabled and cm is None and now - t_in < rs
                if T is not None and base is not None and not waiting_clear:
                    self.last_depth_stamp = st; self.depth_proc_wall = now
                    t0 = time.perf_counter(); self.proc_depth(m, T, base, cm); self.proc_ms = (self.proc_ms + [(time.perf_counter() - t0) * 1e3])[-400:]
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
        mg = self.p['free_margin_m']; rmin = m.range_min + mg
        rr = np.where(np.isfinite(r), r, m.range_max)
        if self.clearing_enabled:
            # NaN/Inf/범위 밖은 LiDAR가 그 공간을 통과했다는 증거가 아니다.
            rr = np.where(np.isfinite(r) & (r >= m.range_min) & (r <= m.range_max), r, -np.inf)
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

    @staticmethod
    def window_min(pb, pr, b, half):
        """방위 pb(rad,[-π,π]) 점들의 거리 pr 중, 각 질의 방위 b 의 열린 구간 (b-half, b+half) 안의 최솟값(없으면 +inf). ±π 경계는 두 구간으로 나눠 처리한다."""
        out = np.full(len(b), np.inf)
        if pb.size == 0: return out
        o = np.argsort(pb); ps = pb[o]; rs = np.append(pr[o], np.inf)
        def seg(lo_ang, hi_ang):
            lo = np.searchsorted(ps, lo_ang, side='right'); hi = np.searchsorted(ps, hi_ang, side='left')
            idx = np.empty(2 * len(b), dtype=np.int64); idx[0::2] = lo; idx[1::2] = hi
            r = np.minimum.reduceat(rs, np.minimum(idx, len(rs) - 1))[0::2]
            return np.where(hi > lo, r, np.inf)
        lo_a, hi_a = b - half, b + half
        out = np.minimum(out, seg(np.maximum(lo_a, -math.pi - 1e-9), np.minimum(hi_a, math.pi + 1e-9)))
        wl = lo_a < -math.pi; wh = hi_a > math.pi
        if wl.any(): out[wl] = np.minimum(out[wl], seg((lo_a + 2 * math.pi)[wl], np.full(wl.sum(), math.pi + 1e-9)))
        if wh.any(): out[wh] = np.minimum(out[wh], seg(np.full(wh.sum(), -math.pi - 1e-9), (hi_a - 2 * math.pi)[wh]))
        return out

    @staticmethod
    def cloud_xyz(m):
        """[V3] PointCloud2 의 x,y,z(float32, 단위 m, 센서 광학 좌표계: x 오른쪽·y 아래·z 전방)를 NumPy 로 한 번에 꺼낸다.
        원본의 point_cloud2.read_points + 파이썬 리스트 컴프리헨션은 점 25만 개에서 프레임당 수백 ms 였다. 필드 오프셋·point_step 은 메시지에서 읽는다."""
        off = {f.name: f.offset for f in m.fields if f.name in ('x', 'y', 'z') and f.datatype == 7 and f.count == 1}
        if len(off) < 3 or m.is_bigendian: raise ValueError('PointCloud2 x/y/z float32 little-endian 필드가 필요합니다')
        n = int(m.width) * int(m.height)
        if n == 0: return np.zeros((0, 3), dtype=np.float32)
        dt = np.dtype({'names': ['x', 'y', 'z'], 'formats': ['<f4'] * 3, 'offsets': [off['x'], off['y'], off['z']], 'itemsize': int(m.point_step)})
        if m.row_step < m.width * m.point_step or len(m.data) != m.row_step * m.height:
            raise ValueError('잘못된 PointCloud2 row_step 또는 길이')
        a = np.ndarray((m.height, m.width), dtype=dt, buffer=m.data, strides=(m.row_step, m.point_step))
        return np.stack([a['x'], a['y'], a['z']], axis=-1).reshape(-1, 3)

    def proc_depth(self, m, T, base, clear_m=None):
        """Depth 한 프레임 처리. 의미(원본과 같음): marking = 장애물 대역(odom z in [depth_z_min,depth_z_max]) 점이 속한 0.05 m 셀;
        release = 그 셀이 카메라 FOV·거리(depth_min..depth_max) 안에 있고, 같은 방향(±ray_window_deg)에 더 가까운 장애물 점이 없을 때 free 증거 1회(n_free_depth 회 연속이면 해제).
        [V3 변경 — fail-closed 방향만] clearing 입력(clear_m)이 설정된 경우 free 증거는 '그 방향에 유효 반환(NaN 아닌 깊이)이 셀 거리 이상에서 min_clear_rays 개 이상' 있을 때만 인정한다.
        유효 반환이 없는 방향(검은 물체·반사·너무 가까움 등으로 깊이가 비어 있음), 짝이 안 맞는 프레임, 버려진/덮어쓴/보류된 프레임은 free 증거가 아니다(원본은 '점이 없음'을 증거로 셈)."""
        R, tv = T; _, _, oyaw = base
        if self.clearing_enabled:
            oyaw = math.atan2(R[1, 2], R[0, 2])  # 광학 +Z의 실제 odom 방위로 FOV를 판정한다.
        self.depth_t = self.get_clock().now().nanoseconds * 1e-9; self.depth_n += 1; self.depth_frame = m.header.frame_id
        if clear_m is not None and (clear_m.header.frame_id != m.header.frame_id
                                    or clear_m.header.stamp != m.header.stamp):
            clear_m = None
        # 손상된 프레임은 기억 셀을 바꾸기 전에 차단한다.
        try:
            xyz = self.cloud_xyz(m).astype(np.float64)
            clearing_xyz = self.cloud_xyz(clear_m) if clear_m is not None else None
        except ValueError:
            self.depth_drop += 1
            return
        fin = np.isfinite(xyz).all(axis=1); self.depth_invalid_pts += int((~fin).sum())
        pts = xyz[fin]; pts = pts[np.einsum('ij,ij->i', pts, pts) < 16.0]                  # 센서로부터 4 m 미만(제곱 비교로 sqrt 생략)
        world = pts @ R.T + tv                                                              # 3D 변환(odom) 후 수평면으로 투영
        world = world[(world[:, 2] >= self.p['depth_z_min_m']) & (world[:, 2] <= self.p['depth_z_max_m'])]
        wx, wy = world[:, 0], world[:, 1]
        # [V3] Marking 공간 중복 제거: 같은 0.05 m 셀의 점은 한 번만 센다(np.unique). 셀 집합은 원본과 같다.
        ij = np.unique(np.stack([np.round(wx / RES).astype(np.int64), np.round(wy / RES).astype(np.int64)], axis=1), axis=0)
        hit_cells = set(map(tuple, ij.tolist()))
        hit_cells = self.drop_self(hit_cells, m.header.stamp)
        for cc in hit_cells:
            e = self.cells.get(cc)
            if e is None: self.cells[cc] = dict(src='depth', free=0, hits=1, t_first=self.depth_t, t_hit=self.depth_t, travel=self.travel)
            elif e['src'] == 'depth': e['free'] = 0; e['hits'] += 1; e['t_hit'] = self.depth_t; e['travel'] = self.travel
        cam_x, cam_y = float(tv[0]), float(tv[1]); half_fov = math.radians(self.p['depth_hfov_deg']) / 2
        cand = [(cc, e) for cc, e in self.cells.items() if e['src'] == 'depth' and cc not in hit_cells]
        if not cand: return
        c = np.array([cc for cc, _ in cand], dtype=np.float64) * RES; dx, dy = c[:, 0] - cam_x, c[:, 1] - cam_y
        d = np.hypot(dx, dy); b = np.arctan2(dy, dx); rel = (b - oyaw + math.pi) % (2 * math.pi) - math.pi
        inview = (d >= self.p['depth_min_m']) & (d <= self.p['depth_max_m']) & (np.abs(rel) <= half_fov)    # FOV·거리 밖은 증거 없음(원본과 동일)
        NB = 1440; BW = 2 * math.pi / NB                                                    # 지원(support) 계산용 0.25° 방위 구간
        # 가림(occlusion): 원본과 같은 규칙을 '정확하게' 계산한다 — 셀 방위 b 의 ±ray_window_deg(열린 구간) 안에 장애물 대역 점이 있고 그중 최소 수평거리가 d-RES 보다 가까우면 증거 없음.
        # 점을 방위순으로 정렬해 셀마다 이분탐색(searchsorted)으로 창을 찾고, np.minimum.reduceat 로 창 최소 거리를 한 번에 구한다(셀×점 이중 반복 제거).
        pr = np.hypot(wx - cam_x, wy - cam_y); pb = np.arctan2(wy - cam_y, wx - cam_x)
        occluded = self.window_min(pb, pr, b, math.radians(self.p['ray_window_deg'])) < d - RES
        ok = inview & ~occluded
        if self.clearing_enabled:
            supported = np.zeros(len(cand), dtype=bool)
            if clear_m is None: self.clear_unpaired += 1
            else:
                cx = clearing_xyz.astype(np.float64); cx = cx[np.isfinite(cx).all(axis=1)]       # 유효 반환만(NaN 제외)
                cx = cx[cx[:, 2] > 0]  # 광학 좌표의 +Z에 실제 유효 반환이 있어야 한다.
                cw = cx @ R.T + tv                                                                         # 센서 원점 = tv, 광선 방향 = (cw - tv)
                cr = np.hypot(cw[:, 0] - cam_x, cw[:, 1] - cam_y); ck = (np.floor((np.arctan2(cw[:, 1] - cam_y, cw[:, 0] - cam_x) % (2 * math.pi)) / BW).astype(np.int64)) % NB
                NR = 64; rb = np.clip((cr / RES).astype(np.int64), 0, NR - 1)
                H = np.bincount(ck * NR + rb, minlength=NB * NR).reshape(NB, NR)                           # (방위 구간, 거리 구간) 유효 반환 수
                S = H[:, ::-1].cumsum(axis=1)[:, ::-1]                                                       # S[k, j] = 거리 구간 j 이상인 반환 수(셀 '이상'에서 본 광선)
                # 셀보다 가까운 반환은 자유 증거가 될 수 없다. marking 밖의 가까운 반환도 가림이다.
                j = np.clip(np.ceil(d / RES).astype(np.int64), 0, NR - 1)
                clear_bearing = np.arctan2(cw[:, 1] - cam_y, cw[:, 0] - cam_x)
                blocked_ray = self.window_min(clear_bearing, cr, b, math.radians(self.p['ray_window_deg'])) < d - RES
                Wi = max(0, int(math.floor(math.radians(self.p['ray_window_deg']) / BW)) - 1)           # 지원 창은 실제 창보다 *안쪽*(더 좁게) → 유효 반환을 적게 세는 보수적 방향
                kb = (np.floor((b % (2 * math.pi)) / BW).astype(np.int64)) % NB; win = (kb[:, None] + np.arange(-Wi, Wi + 1)[None, :]) % NB
                support = S[win, j[:, None]].sum(axis=1)
                supported = (support >= self.p['min_clear_rays']) & ~blocked_ray
            self.clear_no_support += int((ok & ~supported).sum()); ok = ok & supported
        for (cc, e), good in zip(cand, ok.tolist()):
            if good: e['free'] += 1; self.clear_evidence_cells += 1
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

    def status(self, state, reason, now, base=None):
        age = lambda t: None if t == 0.0 else round(now - t, 3)
        d = {'state': state, 'reason': reason, 'stamp': round(now, 3), 'scan_proc_age_s': age(self.scan_t), 'depth_proc_age_s': age(self.depth_t), 'depth_frame': self.depth_frame,
             'scan_processed': self.scan_n, 'depth_processed': self.depth_n, 'scan_dropped': self.scan_drop, 'depth_dropped': self.depth_drop, 'cells': len(self.cells),
             'depth_cells': sum(1 for e in self.cells.values() if e['src'] == 'depth'), 'policy': 'v2', 'noise_dropped': self.noise_dropped, 'self_ignored': self.self_ignored,
             'pose_jumps': self.pose_jumps, 'operator_cleared': self.operator_cleared, 'odom_travel_m': round(self.travel, 2),
             'v3': {'clearing_mode': 'valid_returns' if self.clearing_enabled else 'legacy_absence', 'depth_superseded': self.depth_superseded, 'depth_stale': self.depth_stale,
                    'ttl_expired_retained': getattr(self, 'ttl_expired_retained', 0), 'clear_unpaired': self.clear_unpaired, 'clear_no_support': self.clear_no_support, 'clear_evidence_cells': self.clear_evidence_cells, 'depth_invalid_pts': self.depth_invalid_pts,
                    'proc_ms': ({'p50': round(float(np.percentile(self.proc_ms, 50)), 1), 'p95': round(float(np.percentile(self.proc_ms, 95)), 1), 'max': round(max(self.proc_ms), 1)} if self.proc_ms else None)}}
        if base is not None:
            near = [self.classify(c, e, base, now) for c, e in self.cells.items() if math.hypot(c[0] * RES - base[0], c[1] * RES - base[1]) <= self.p['block_radius_m']]
            blk = [n for n in near if n['in_approach_footprint']]; cnt = {}
            for n in near: cnt[n['cls']] = cnt.get(n['cls'], 0) + 1
            d['near'] = {'n': len(near), 'by_class': cnt, 'in_approach_footprint': len(blk), 'nearest_m': min((n['dist'] for n in near), default=None),
                         'max_travel_since_hit_m': max((n['travel_since_hit_m'] for n in near), default=0.0)}
            if blk:
                w = sorted(blk, key=lambda n: (n['cls'] == 'LIVE', n['dist']))[0]      # report a non-live blocker first: it is the one that needs a decision
                d['blocked_by_memory'] = {'cells': len(blk), 'by_class': {k: sum(1 for n in blk if n['cls'] == k) for k in {n['cls'] for n in blk}}, 'example': w, 'resume_condition': w['resume']}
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
        # 시간이나 센서 heartbeat로는 셀의 가시성과 재관측을 확인할 수 없다.
        # 분리 모드에서는 TTL 초과를 진단으로만 집계하며 free 해제는 실제 관측으로 결정한다.
        aged = [c for c, e in self.cells.items()
                if e['hits'] < self.p['min_hits_' + e['src']]
                and now - e['t_hit'] > self.p['unconfirmed_ttl_s']]
        self.ttl_expired_retained = len(aged)
        if not self.clearing_enabled:
            # 대조용 legacy 모드는 후보의 TTL 동작을 유지한다.
            pause = self.p['unconfirmed_pause_s']
            alive = {'scan': now - self.scan_t <= pause,
                     'depth': self.depth_t != 0.0 and now - self.depth_t <= max(pause, 2.0 / self.p['max_depth_hz'])}
            for c in aged:
                if alive[self.cells[c]['src']]:
                    del self.cells[c]
                    self.noise_dropped += 1
                    self.ttl_expired_retained -= 1
        sel = [c for c in self.cells if math.hypot(c[0] * RES - bx, c[1] * RES - by) <= mr]
        from std_msgs.msg import Header
        hdr = Header(); hdr.stamp = self.get_clock().now().to_msg()
        if self.in_base:                                                  # robot frame: the monitor needs no odom TF for this source
            cs, sn = math.cos(byaw), math.sin(byaw); hdr.frame_id = self.base
            pts = [((c[0] * RES + dx - bx) * cs + (c[1] * RES + dy - by) * sn, -(c[0] * RES + dx - bx) * sn + (c[1] * RES + dy - by) * cs, 0.05) for c in sel for dx in (-h, h) for dy in (-h, h)] or [(100.0, 100.0, 5.0)]
        else:
            hdr.frame_id = self.odom
            pts = [(c[0] * RES + dx, c[1] * RES + dy, 0.05) for c in sel for dx in (-h, h) for dy in (-h, h)] or [(100.0, 100.0, 5.0)]
        self.pub.publish(point_cloud2.create_cloud_xyz32(hdr, pts)); self.status('OK', '', now, base)


def main():
    rclpy.init(); n = ObstacleMemory()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
