#!/usr/bin/env python3
"""Offline provenance trace of obstacle-memory cells from a recorded Office run (no ROS graph).
Replays /scan, /depth_obstacles/points and /tf of a bag through a MIRROR of the fixed obstacle_memory_node logic (same marking / release rules,
same parameters, TF looked up at the message stamp with the 0.4 s retry) and records for every cell: source sensor, first observation (stamp, raw
sensor-frame coordinates, robot pose), last re-observation, every release attempt and why it gave no evidence.
usage: memory_trace_offline.py <bag_dir> <out.json> [t_report_s_after_bag_start]"""
import json, math, sys
import numpy as np
import rosbag2_py, tf2_ros, rclpy.time, rclpy.duration
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import Odometry
RES = 0.05
P = dict(n_free_scan=5, n_free_depth=3, retry_s=0.4, free_margin_m=0.06, depth_min_m=0.55, depth_max_m=2.8, depth_hfov_deg=60.0, keep_range_m=3.5, max_cells=4000, depth_z_min_m=-0.10, depth_z_max_m=1.0)
def yaw_of(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
def rot_of(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])

def main(bag, out, t_report=None):
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    buf = tf2_ros.BufferCore(rclpy.duration.Duration(seconds=3600.0)); cells = {}; dead = []; pend = []; t0 = None; gt = []; odom = []; scans = []
    def look(frame, stamp, target='odom'):
        try: return buf.lookup_transform_core(target, frame, stamp)
        except Exception: return None
    def new_cell(c, src, st, base, raw):
        cells[c] = dict(cell=[round(c[0] * RES, 3), round(c[1] * RES, 3)], src=src, t_first=round(st - t0, 3), base_first=[round(v, 3) for v in base], raw_first=raw, hits=1, t_last_hit=round(st - t0, 3), free=0, free_max=0,
                        n=dict(free_inc=0, reset=0, blind=0, out_of_range=0, out_of_fov=0, occluded=0, no_ray=0), last_no_evidence=None)
    def release(c, st, why):
        e = cells.pop(c); e['t_released'] = round(st - t0, 3); e['release'] = why; dead.append(e)
    def proc_scan(m, tr, base, st):
        ox, oy, oyaw = tr.transform.translation.x, tr.transform.translation.y, yaw_of(tr.transform.rotation)
        rg = np.asarray(m.ranges, dtype=np.float64); n = rg.size; a_s = m.angle_min + np.arange(n) * m.angle_increment; ang = oyaw + a_s
        ok = np.isfinite(rg) & (rg >= m.range_min) & (rg < m.range_max * 0.98)
        cx = np.round((ox + rg[ok] * np.cos(ang[ok])) / RES).astype(int); cy = np.round((oy + rg[ok] * np.sin(ang[ok])) / RES).astype(int); hit = {}
        for i, c in zip(np.nonzero(ok)[0], zip(cx.tolist(), cy.tolist())): hit.setdefault(c, i)
        for c, i in hit.items():
            e = cells.get(c)
            if e is None: new_cell(c, 'scan', st, base, dict(frame=m.header.frame_id, range=round(float(rg[i]), 3), bearing_deg=round(math.degrees(a_s[i]), 1)))
            elif e['src'] == 'scan': e['free'] = 0; e['hits'] += 1; e['t_last_hit'] = round(st - t0, 3)
        mg = P['free_margin_m']; rmin = m.range_min + mg; rr = np.where(np.isfinite(rg), rg, m.range_max)
        for c, e in list(cells.items()):
            if e['src'] != 'scan' or c in hit: continue
            x, y = c[0] * RES, c[1] * RES; d = math.hypot(x - ox, y - oy)
            if d < rmin: e['n']['blind'] += 1; e['last_no_evidence'] = f'LiDAR blind band: {d:.3f} m from the laser < range_min+margin {rmin:.2f}'; continue
            if d > m.range_max * 0.9: e['n']['out_of_range'] += 1; continue
            half = math.atan2(RES * 0.75, d); b = math.atan2(y - oy, x - ox); idx = np.nonzero(np.abs((ang - b + math.pi) % (2 * math.pi) - math.pi) <= half)[0]
            if idx.size and np.all(rr[idx] >= d + mg): e['free'] += 1; e['free_max'] = max(e['free_max'], e['free']); e['n']['free_inc'] += 1
            elif idx.size: e['free'] = 0; e['n']['reset'] += 1; e['last_no_evidence'] = f'a ray covering the cell returned {float(rr[idx].min()):.3f} m < cell range {d:.3f} + margin {mg}'
            else: e['n']['no_ray'] += 1
        for c in [c for c, e in cells.items() if e['src'] == 'scan' and e['free'] >= P['n_free_scan']]: release(c, st, 'scan free evidence')
        for c in [c for c in cells if math.hypot(c[0] * RES - ox, c[1] * RES - oy) > P['keep_range_m']]: release(c, st, 'beyond keep_range')
    def proc_depth(m, tr, btr, base, st):
        R = rot_of(tr.transform.rotation); tv = np.array([tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z]); oyaw = yaw_of(btr.transform.rotation)
        pts = np.array([(p[0], p[1], p[2]) for p in point_cloud2.read_points(m, field_names=('x', 'y', 'z'), skip_nans=True)], dtype=np.float64).reshape(-1, 3)
        pts = pts[np.isfinite(pts).all(axis=1) & (np.linalg.norm(pts, axis=1) < 4.0)]; w = pts @ R.T + tv; keep = (w[:, 2] >= P['depth_z_min_m']) & (w[:, 2] <= P['depth_z_max_m']); pts, w = pts[keep], w[keep]
        wx, wy = w[:, 0], w[:, 1]; hit = {}
        for i, c in enumerate(zip(np.round(wx / RES).astype(int).tolist(), np.round(wy / RES).astype(int).tolist())): hit.setdefault(c, i)
        for c, i in hit.items():
            e = cells.get(c)
            if e is None: new_cell(c, 'depth', st, base, dict(frame=m.header.frame_id, xyz=[round(float(v), 3) for v in pts[i]], height_m=round(float(w[i, 2]), 3)))
            elif e['src'] == 'depth': e['free'] = 0; e['hits'] += 1; e['t_last_hit'] = round(st - t0, 3)
        cam_x, cam_y = float(tv[0]), float(tv[1]); half_fov = math.radians(P['depth_hfov_deg']) / 2; pb = np.arctan2(wy - cam_y, wx - cam_x); pr = np.hypot(wx - cam_x, wy - cam_y)
        for c, e in list(cells.items()):
            if e['src'] != 'depth' or c in hit: continue
            x, y = c[0] * RES, c[1] * RES; d = math.hypot(x - cam_x, y - cam_y); b = math.atan2(y - cam_y, x - cam_x); rel = (b - oyaw + math.pi) % (2 * math.pi) - math.pi
            if d < P['depth_min_m']: e['n']['blind'] += 1; e['last_no_evidence'] = f'Depth blind band: {d:.3f} m from the camera < {P["depth_min_m"]}'; continue
            if d > P['depth_max_m']: e['n']['out_of_range'] += 1; continue
            if abs(rel) > half_fov: e['n']['out_of_fov'] += 1; e['last_no_evidence'] = f'outside the Depth FOV: bearing {math.degrees(rel):.0f} deg'; continue
            near = np.abs((pb - b + math.pi) % (2 * math.pi) - math.pi) < math.radians(2.0)
            if near.any() and np.min(pr[near]) < d - RES: e['n']['occluded'] += 1; continue
            e['free'] += 1; e['free_max'] = max(e['free_max'], e['free']); e['n']['free_inc'] += 1
        for c in [c for c, e in cells.items() if e['src'] == 'depth' and e['free'] >= P['n_free_depth']]: release(c, st, 'depth free evidence')
    def drain(now):
        keep = []
        for kind, m, t_in in pend:
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9; stamp = rclpy.time.Time.from_msg(m.header.stamp)
            tr = look(m.header.frame_id, stamp); btr = look('base_footprint', stamp)
            if tr is not None and btr is not None:
                base = (btr.transform.translation.x, btr.transform.translation.y, yaw_of(btr.transform.rotation))
                proc_scan(m, tr, base, st) if kind == 's' else proc_depth(m, tr, btr, base, st)
            elif now - t_in < P['retry_s']: keep.append((kind, m, t_in))
        pend[:] = keep
    snaps = {}
    while r.has_next():
        topic, data, t = r.read_next(); now = t * 1e-9
        if topic in ('/tf', '/tf_static'):
            for x in deserialize_message(data, TFMessage).transforms:
                (buf.set_transform_static if topic == '/tf_static' else buf.set_transform)(x, 'bag')
            continue
        if topic == '/scan':
            m = deserialize_message(data, LaserScan); st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if t0 is None: t0 = st
            pend.append(('s', m, now)); scans.append((st, m))
        elif topic == '/depth_obstacles/points' and t0 is not None: pend.append(('d', deserialize_message(data, PointCloud2), now))
        elif topic == '/ground_truth/odom' and t0 is not None:
            m = deserialize_message(data, Odometry); gt.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 - t0, m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation), m.twist.twist.linear.x, m.twist.twist.angular.z))
        elif topic == '/odom_nav2' and t0 is not None:
            m = deserialize_message(data, Odometry); odom.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 - t0, m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation)))
        else: continue
        drain(now)
        if t0 is not None and scans:
            k = int((scans[-1][0] - t0) // 5)
            if k not in snaps and odom:
                bx, by, byaw = odom[-1][1:4]; near = [(math.hypot(c[0] * RES - bx, c[1] * RES - by), c) for c in cells]
                snaps[k] = dict(t=k * 5, cells=len(cells), depth_cells=sum(1 for e in cells.values() if e['src'] == 'depth'), within_0p25=sum(1 for d, _ in near if d < 0.25), nearest=round(min((d for d, _ in near), default=9.9), 3))
    # ---- report at t_report (default: end of bag): every live cell within 0.30 m of the base
    T = t_report if t_report is not None else (scans[-1][0] - t0)
    st_m = min(scans, key=lambda s: abs(s[0] - t0 - T)); m = st_m[1]; ob = min(odom, key=lambda o: abs(o[0] - T)); bx, by, byaw = ob[1:4]
    rg = np.asarray(m.ranges); ok = np.isfinite(rg) & (rg >= m.range_min); a = m.angle_min + np.arange(rg.size) * m.angle_increment; lx = 0.103 + rg[ok] * np.cos(a[ok]); ly = rg[ok] * np.sin(a[ok])
    rep = []
    for c, e in cells.items():
        x, y = c[0] * RES, c[1] * RES; dx, dy = x - bx, y - by; d = math.hypot(dx, dy)
        if d > 0.30: continue
        fx, fy = dx * math.cos(byaw) + dy * math.sin(byaw), -dx * math.sin(byaw) + dy * math.cos(byaw)
        dl = np.hypot(lx - fx, ly - fy); bear = math.atan2(fy, fx - 0.103); bi = np.nonzero(np.abs((a - bear + math.pi) % (2 * math.pi) - math.pi) < math.radians(4))[0]; rb = rg[bi][np.isfinite(rg[bi])]
        e2 = dict(e, dist_from_base_m=round(d, 3), in_base_frame=[round(fx, 3), round(fy, 3)], inside_footprint_r0p19=bool(d < 0.19), nearest_live_scan_point_m=round(float(dl.min()), 3) if len(dl) else None,
                  live_scan_range_on_this_bearing_m=round(float(rb.min()), 3) if len(rb) else None, cell_range_from_laser_m=round(math.hypot(fx - 0.103, fy), 3), age_since_last_hit_s=round(T - e['t_last_hit'], 1)); rep.append(e2)
    rep.sort(key=lambda e: e['dist_from_base_m'])
    json.dump(dict(bag=bag, t_report=T, base_at_report=[round(v, 3) for v in (bx, by, byaw)], live_cells=len(cells), released=len(dead), near=rep, snapshots=[snaps[k] for k in sorted(snaps)],
                   released_summary={k: sum(1 for e in dead if e['release'] == k) for k in {e['release'] for e in dead}}, gt=[list(map(lambda v: round(v, 3), g)) for g in gt[::25]], odom=[list(map(lambda v: round(v, 3), g)) for g in odom[::5]]), open(out, 'w'))
    print('t_report', round(T, 1), 'live cells', len(cells), 'released', len(dead), 'near(<0.30 m):', len(rep), 'inside footprint:', sum(e['inside_footprint_r0p19'] for e in rep))
    for s in [snaps[k] for k in sorted(snaps)][:12]: print('  ', s)
    for e in rep[:12]:
        print(f"  {e['src']:5s} cell {e['cell']} base-frame {e['in_base_frame']} d={e['dist_from_base_m']} first t={e['t_first']} raw={e['raw_first']} base_first={e['base_first']} hits={e['hits']} last_hit t={e['t_last_hit']} free={e['free']}/{e['free_max']} n={e['n']} live_scan_nearest={e['nearest_live_scan_point_m']} bearing_range={e['live_scan_range_on_this_bearing_m']} | {e['last_no_evidence']}")
if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2], float(sys.argv[3]) if len(sys.argv) > 3 else None)
