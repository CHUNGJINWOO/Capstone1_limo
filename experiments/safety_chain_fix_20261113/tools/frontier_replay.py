#!/usr/bin/env python3
"""Replay of the explore_lite frontier search (FrontierSearch::searchFrom) on the /global_costmap/costmap messages of a recorded run, plus a
counterfactual at the end of the run: the same search after removing lethal cells that were marked by the obstacle memory and are not on the SLAM map.
The counterfactual re-inflates with the Nav2 inflation radius (0.28 m); it is an approximation (layers are not recorded separately).
Run with PYTHONNOUSERSITE=1 (system numpy/scipy).  usage: frontier_replay.py <out.json> <name=run_dir> [...]"""
import json, math, sys
import numpy as np
from scipy import ndimage
import rosbag2_py, tf2_ros, rclpy.time, rclpy.duration
from rclpy.serialization import deserialize_message
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_msgs.msg import TFMessage
INFL = 0.28


def yaw_of(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def frontier_search(arr, rc):
    """arr: OccupancyGrid values (-1 unknown, 0 free, 1..100 cost). explore_lite starts at the nearest cost-0 cell and walks only cells whose cost is
    <= the current one, i.e. only cost-0 cells; a frontier is an unknown cell 4-adjacent to that region; frontiers shorter than 0.35 m (7 cells) are dropped."""
    free = (arr == 0)
    if not free.any(): return dict(start_free_dist_cells=None, region_cells=0, frontier_cells=0, frontiers_ge_0p35m=0, robot_cell_cost=int(arr[rc]))
    rr, cc = np.nonzero(free); d = np.abs(rr - rc[0]) + np.abs(cc - rc[1]); k = int(np.argmin(d)); s = (int(rr[k]), int(cc[k]))
    lab, _ = ndimage.label(free); region = (lab == lab[s]); unk = (arr == -1)
    nb = np.zeros_like(region); nb[1:, :] |= region[:-1, :]; nb[:-1, :] |= region[1:, :]; nb[:, 1:] |= region[:, :-1]; nb[:, :-1] |= region[:, 1:]
    fr = unk & nb; fl, fn = ndimage.label(fr, structure=np.ones((3, 3))); sizes = ndimage.sum(fr, fl, range(1, fn + 1)) if fn else []
    return dict(start_free_dist_cells=int(d[k]), region_cells=int(region.sum()), frontier_cells=int(fr.sum()), frontiers_ge_0p35m=int(np.sum(np.array(sizes) >= 7)), robot_cell_cost=int(arr[rc]))


res = {}
for spec in sys.argv[2:]:
    name, d = spec.split('=', 1)
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=d + '/bag', storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    buf = tf2_ros.BufferCore(rclpy.duration.Duration(seconds=3600.0)); series = []; mem_world = set(); t_first = None; last = None; last_map = None; first_zero = None
    while r.has_next():
        topic, data, t = r.read_next()
        if topic in ('/tf', '/tf_static'):
            for x in deserialize_message(data, TFMessage).transforms: (buf.set_transform_static if topic == '/tf_static' else buf.set_transform)(x, 'bag')
        elif topic == '/collision_monitor/memory_points':
            m = deserialize_message(data, PointCloud2)
            try: tr = buf.lookup_transform_core('map', m.header.frame_id, rclpy.time.Time())
            except Exception: continue
            y = yaw_of(tr.transform.rotation); c, s = math.cos(y), math.sin(y); tx, ty = tr.transform.translation.x, tr.transform.translation.y
            for p in point_cloud2.read_points(m, field_names=('x', 'y', 'z'), skip_nans=True):
                if abs(p[0]) < 50: mem_world.add((round((tx + p[0] * c - p[1] * s) / 0.05), round((ty + p[0] * s + p[1] * c) / 0.05)))
        elif topic == '/map': last_map = deserialize_message(data, OccupancyGrid)
        elif topic == '/global_costmap/costmap':
            g = deserialize_message(data, OccupancyGrid); st = g.header.stamp.sec + g.header.stamp.nanosec * 1e-9
            if t_first is None: t_first = st
            try: tr = buf.lookup_transform_core('map', 'base_footprint', rclpy.time.Time())
            except Exception: continue
            arr = np.array(g.data, dtype=np.int16).reshape(g.info.height, g.info.width); rs = g.info.resolution; ox, oy = g.info.origin.position.x, g.info.origin.position.y
            rc = (int((tr.transform.translation.y - oy) / rs), int((tr.transform.translation.x - ox) / rs))
            if not (0 <= rc[0] < arr.shape[0] and 0 <= rc[1] < arr.shape[1]): continue
            f = frontier_search(arr, rc); f['t'] = round(st - t_first, 1); series.append(f); snap = (g, arr, rc, set(mem_world), last_map, f)
            if f['frontiers_ge_0p35m'] == 0 and first_zero is None: first_zero = snap
            last = snap
    zero = [x for x in series if x['frontiers_ge_0p35m'] == 0]
    out = dict(samples=len(series), first_zero_frontier_t=zero[0]['t'] if zero else None, zero_frontier_samples=len(zero), min_frontiers=min(x['frontiers_ge_0p35m'] for x in series),
               timeline_t_frontiers_region_robotcost_freedist=[(x['t'], x['frontiers_ge_0p35m'], x['region_cells'], x['robot_cell_cost'], x['start_free_dist_cells']) for x in series[::max(1, len(series) // 14)]])
    g, arr, rc, M, mp, f = first_zero or last; H, W = arr.shape; rs = g.info.resolution; ox, oy = g.info.origin.position.x, g.info.origin.position.y
    unk = (arr == -1); lethal = (arr == 100); static_occ = np.zeros_like(lethal); memmask = np.zeros_like(lethal)
    if mp is not None:
        ma = np.array(mp.data, dtype=np.int16).reshape(mp.info.height, mp.info.width); yy, xx = np.nonzero(ma >= 65)
        wx = mp.info.origin.position.x + (xx + 0.5) * mp.info.resolution; wy = mp.info.origin.position.y + (yy + 0.5) * mp.info.resolution
        r_ = ((wy - oy) / rs).astype(int); c_ = ((wx - ox) / rs).astype(int); ok = (r_ >= 0) & (r_ < H) & (c_ >= 0) & (c_ < W); static_occ[r_[ok], c_[ok]] = True
    for ix, iy in M:
        c_ = int((ix * 0.05 - ox) / rs); r_ = int((iy * 0.05 - oy) / rs)
        if 0 <= r_ < H and 0 <= c_ < W: memmask[r_, c_] = True
    sd = ndimage.binary_dilation(static_occ, iterations=1); md = ndimage.binary_dilation(memmask, iterations=1)
    def recompute(L):
        dist = ndimage.distance_transform_edt(~L) * rs; a2 = np.where(unk, -1, np.where(dist <= INFL + 1e-6, 50, 0)).astype(np.int16); a2[L] = 100; return frontier_search(a2, rc)
    # which lethal cells close the cost-0 region around the robot: lethal cells within 0.6 m of the robot
    yy, xx = np.nonzero(lethal); dr = np.hypot((yy - rc[0]) * rs, (xx - rc[1]) * rs); near = dr < 0.6
    out['at_first_zero_or_end'] = dict(t=f['t'], recorded=f,
        lethal_cells=dict(total=int(lethal.sum()), on_slam_map=int((lethal & sd).sum()), memory_marked_not_on_slam_map=int((lethal & md & ~sd).sum()), neither=int((lethal & ~md & ~sd).sum())),
        lethal_within_0p6m_of_robot=dict(total=int(near.sum()), on_slam_map=int((sd[yy[near], xx[near]]).sum()), memory_marked_not_on_slam_map=int((md[yy[near], xx[near]] & ~sd[yy[near], xx[near]]).sum()),
                                         nearest_m=round(float(dr.min()), 3) if len(dr) else None),
        recomputed_all_lethal=recompute(lethal), without_memory_only_lethal=recompute(lethal & ~(md & ~sd)), slam_map_cells_only=recompute(lethal & sd))
    res[name] = out
json.dump(res, open(sys.argv[1], 'w'), indent=1)
for k, v in res.items():
    print(k, '| samples', v['samples'], '| first zero-frontier t', v['first_zero_frontier_t'], '| zero samples', v['zero_frontier_samples'], '| min frontiers', v['min_frontiers'])
    print('   timeline', v['timeline_t_frontiers_region_robotcost_freedist'])
    a = v['at_first_zero_or_end']; print('   at t', a['t'], a['recorded']); print('   lethal', a['lethal_cells'], '| near robot', a['lethal_within_0p6m_of_robot'])
    print('   frontiers: recomputed', a['recomputed_all_lethal']['frontiers_ge_0p35m'], '| without memory-only', a['without_memory_only_lethal']['frontiers_ge_0p35m'], '| SLAM-map cells only', a['slam_map_cells_only']['frontiers_ge_0p35m'],
          '| region cells', a['recomputed_all_lethal']['region_cells'], a['without_memory_only_lethal']['region_cells'], a['slam_map_cells_only']['region_cells'])
