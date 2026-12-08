#!/usr/bin/env python3
"""a1_rep2_divergence.py - why does the offline replay of chair_legs_rep2 publish different memory point sets than the live run recorded?

Replays the bag through the REAL fixed2 obstacle_memory_node (fake runtime of tools/a1_regression.py, read-only import) and measures:
  * point-set agreement with the recorded /collision_monitor/memory_points (stamp match +-30 ms, 0.1 mm rounding), per time bin
  * the node's own counters over the bag (scan/depth processed & dropped, noise_dropped, self_ignored) vs the deltas of the RECORDED status counters
  * every LiDAR hit that lands in a watched cell, with its odom coordinates and its distance to the nearest cell boundary (5 cm grid at multiples of 0.025)
  * presence of watched cells at the end
Perturbation options (sensitivity test, never written back): --tf-dy / --tf-dx add a constant offset (m) to every odom->base_footprint transform;
--tf-dyaw adds a yaw offset (rad). A cell whose existence flips under sub-millimetre perturbations is boundary-sensitive.
usage: source /opt/ros/humble/setup.bash; PYTHONNOUSERSITE=1 python3 tools/a1_rep2_divergence.py <bag_dir> <out.json> [--tf-dy 0.0005] [--watch 2.45,-0.80;2.50,-0.80]"""
import argparse, json, math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import a1_regression as A                                               # loads fixed2/fixed3 node modules read-only, fake runtime classes
import numpy as np, rosbag2_py, rclpy.duration, tf2_ros
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs_py import point_cloud2

RES = 0.05


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('bag'); ap.add_argument('out'); ap.add_argument('--tf-dx', type=float, default=0.0); ap.add_argument('--tf-dy', type=float, default=0.0)
    ap.add_argument('--tf-dyaw', type=float, default=0.0); ap.add_argument('--watch', default='2.45,-0.80;2.50,-0.80;2.45,-0.85;2.55,-0.80')
    ap.add_argument('--variant', default='fixed2', choices=['fixed2', 'fixed3'])
    ap.add_argument('--seed', default='', help='hypothesis test: cells assumed to exist BEFORE the bag started, "x,y,src,hits;..." inserted at the first tick')
    a = ap.parse_args()
    seeds = [(int(round(float(s.split(',')[0]) / RES)), int(round(float(s.split(',')[1]) / RES)), s.split(',')[2], int(s.split(',')[3])) for s in a.seed.split(';') if s]
    watch = {(int(round(float(p.split(',')[0]) / RES)), int(round(float(p.split(',')[1]) / RES))) for p in a.watch.split(';') if p}
    core = tf2_ros.BufferCore(rclpy.duration.Duration(seconds=3600.0)); clock = A.FClock(); n = (A.R3 if a.variant == 'fixed3' else A.R2)(A.LAUNCH_OVERRIDES, core, clock); a1_at = []   # (header stamp of the memory_points, A1 dict)
    hits = {c: [] for c in watch}; t0_box = [None]
    orig = n.proc_scan

    def proc_scan(m, pose):                                             # same hit computation as the node (proc_scan), logged for watched cells, then the original runs
        ox, oy, oyaw = pose; r = np.asarray(m.ranges, dtype=np.float64); ang = oyaw + m.angle_min + np.arange(r.size) * m.angle_increment
        ok = np.isfinite(r) & (r >= m.range_min) & (r < m.range_max * 0.98); hx, hy = ox + r[ok] * np.cos(ang[ok]), oy + r[ok] * np.sin(ang[ok]); rr = r[ok]
        ci, cj = np.round(hx / RES).astype(int), np.round(hy / RES).astype(int)
        for k in range(len(hx)):
            c = (int(ci[k]), int(cj[k]))
            if c in hits:
                bx = abs(abs(hx[k] / RES - ci[k]) - 0.5) * RES; by = abs(abs(hy[k] / RES - cj[k]) - 0.5) * RES      # distance to the nearest cell edge in x / y (m)
                hits[c].append((round(clock.ns * 1e-9 - t0_box[0], 3), round(float(rr[k]), 4), round(float(hx[k]), 5), round(float(hy[k]), 5), round(float(min(bx, by)), 5)))
        return orig(m, pose)
    n.proc_scan = proc_scan
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    tm = {t.name: t.type for t in r.get_all_topics_and_types()}
    keep = ['/tf', '/tf_static', '/clock', '/scan', '/depth_obstacles/points', '/collision_monitor/memory_points', '/collision_monitor/memory_status']
    r.set_filter(rosbag2_py.StorageFilter(topics=[k for k in keep if k in tm]))
    sim = None; t0 = None; next_tick = None; rec_pts = []; rec_status = []; pub = []

    def tick(ts):
        clock.ns = int(round(ts * 1e9)); k = len(n.pubs); n.tick()
        for tp, msg in n.pubs[k:]:
            if tp == '/collision_monitor/memory_status':
                j = json.loads(msg.data)
                if 'memory_block_points' in j and 'stamp' in j['memory_block_points']: a1_at.append((j['memory_block_points']['stamp'], j['memory_block_points']))
            if tp == '/collision_monitor/memory_points':
                pub.append((msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, sorted((round(float(p[0]), 4), round(float(p[1]), 4)) for p in point_cloud2.read_points(msg, field_names=('x', 'y'), skip_nans=True))))
    while r.has_next():
        tp, data, tb = r.read_next(); m = deserialize_message(data, get_message(tm[tp]))
        if tp == '/clock':
            sim = m.clock.sec + m.clock.nanosec * 1e-9
            if t0 is None:
                t0 = sim; t0_box[0] = sim; next_tick = sim
                for i, j, src, h in seeds: n.cells[(i, j)] = dict(src=src, free=0, hits=h, t_first=sim, t_hit=sim, travel=0.0)
            while next_tick <= sim: tick(next_tick); next_tick += 0.05
            continue
        if t0 is None: continue
        clock.ns = int(round(sim * 1e9))
        if tp in ('/tf', '/tf_static'):
            for x in m.transforms:
                if tp == '/tf' and x.header.frame_id == 'odom' and x.child_frame_id == 'base_footprint' and (a.tf_dx or a.tf_dy or a.tf_dyaw):
                    x.transform.translation.x += a.tf_dx; x.transform.translation.y += a.tf_dy
                    if a.tf_dyaw:
                        q = x.transform.rotation; yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)) + a.tf_dyaw; q.z, q.w = math.sin(yaw / 2), math.cos(yaw / 2); q.x = q.y = 0.0
                (core.set_transform_static if tp == '/tf_static' else core.set_transform)(x, 'bag')
        elif tp == '/scan': n.on_scan(m)
        elif tp == '/depth_obstacles/points': n.on_depth(m)
        elif tp == '/collision_monitor/memory_points': rec_pts.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, sorted((round(float(p[0]), 4), round(float(p[1]), 4)) for p in point_cloud2.read_points(m, field_names=('x', 'y'), skip_nans=True))))
        elif tp == '/collision_monitor/memory_status': rec_status.append((sim, json.loads(m.data)))
    pt = np.array([p[0] for p in pub]); bins = {}; same = matched = 0; samples = {}
    for st, pts in rec_pts:
        k = int(np.argmin(np.abs(pt - st)))
        if abs(pt[k] - st) > 0.03: continue
        matched += 1; eq = pts == pub[k][1]; same += int(eq); b = int((st - t0) // 10) * 10; e = bins.setdefault(b, [0, 0]); e[0] += 1; e[1] += int(eq)
        if not eq and b not in samples:                                   # first differing message of each 10 s bin: which points differ (base frame)
            sa, sb = set(pts), set(pub[k][1]); samples[b] = dict(t_rel=round(st - t0, 2), recorded_n=len(pts), replay_n=len(pub[k][1]), only_recorded=sorted(sa - sb)[:12], only_replay=sorted(sb - sa)[:12])
    a1cmp = None
    if a1_at:                                                             # fixed3: A1 of the replay vs points inside the rectangle in the RECORDED message with the same stamp
        at = np.array([x[0] for x in a1_at]); a1cmp = dict(matched=0, identical_set_samples=0, identical_set_count_equal=0, all_samples_count_equal=0, recorded_inside_hist={})
        for st, pts in rec_pts:
            k = int(np.argmin(np.abs(at - st)))
            if abs(at[k] - st) > 0.03: continue
            kp = int(np.argmin(np.abs(pt - st))); same_set = abs(pt[kp] - st) <= 0.03 and pts == pub[kp][1]
            inside = sum(1 for x, y in pts if abs(x) < 50 and abs(x) <= 0.19 and abs(y) <= 0.14); n1 = a1_at[k][1]['points_in_approach_footprint']
            a1cmp['matched'] += 1; a1cmp['all_samples_count_equal'] += int(inside == n1); a1cmp['recorded_inside_hist'][str(inside)] = a1cmp['recorded_inside_hist'].get(str(inside), 0) + 1
            if same_set: a1cmp['identical_set_samples'] += 1; a1cmp['identical_set_count_equal'] += int(inside == n1)
    keys = ('scan_processed', 'scan_dropped', 'depth_processed', 'depth_dropped', 'noise_dropped', 'self_ignored', 'pose_jumps')
    rec_delta = {k: rec_status[-1][1].get(k, 0) - rec_status[0][1].get(k, 0) for k in keys} if rec_status else None
    rep_cnt = dict(scan_processed=n.scan_n, scan_dropped=n.scan_drop, depth_processed=n.depth_n, depth_dropped=n.depth_drop, noise_dropped=n.noise_dropped, self_ignored=n.self_ignored, pose_jumps=n.pose_jumps)
    out = dict(bag=a.bag, perturbation=dict(tf_dx=a.tf_dx, tf_dy=a.tf_dy, tf_dyaw=a.tf_dyaw), seeds=a.seed, variant=a.variant, a1_vs_recorded=a1cmp, matched=matched, identical=same, identical_by_10s_bin={str(k): v for k, v in sorted(bins.items())},
               recorded_status_first=dict((k, rec_status[0][1].get(k)) for k in keys + ('cells', 'depth_cells')) if rec_status else None,
               recorded_counter_delta_over_bag=rec_delta, replay_counters_over_bag=rep_cnt,
               watched_cells_alive_at_end={f'{c[0] * RES:.2f},{c[1] * RES:.2f}': (c in n.cells) and dict(src=n.cells[c]['src'], hits=n.cells[c]['hits'], free=n.cells[c]['free']) for c in watch},
               watched_hits={f'{c[0] * RES:.2f},{c[1] * RES:.2f}': dict(n=len(v), min_edge_margin_m=min((h[4] for h in v), default=None), median_edge_margin_m=float(np.median([h[4] for h in v])) if v else None,
                                                                         first=v[:3], last=v[-3:]) for c, v in hits.items()},
               cells_at_end=len(n.cells), first_difference_per_10s_bin={str(k): v for k, v in sorted(samples.items())})
    json.dump(out, open(a.out, 'w'), indent=1)
    print(json.dumps({k: out[k] for k in ('perturbation', 'matched', 'identical', 'identical_by_10s_bin', 'recorded_counter_delta_over_bag', 'replay_counters_over_bag', 'watched_cells_alive_at_end')}))
    for c, v in out['watched_hits'].items(): print('  hits', c, v['n'], 'min/median edge margin', v['min_edge_margin_m'], v['median_edge_margin_m'])


if __name__ == '__main__':
    main()
