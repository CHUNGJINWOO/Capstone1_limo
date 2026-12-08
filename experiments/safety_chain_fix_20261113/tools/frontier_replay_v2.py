#!/usr/bin/env python3
"""frontier_replay_v2.py - CORRECTED COPY of tools/frontier_replay.py (the original is kept unchanged).

What is corrected / new (each item cites the source it follows):
 1. Frontier search follows explore_lite FrontierSearch::searchFrom EXACTLY (capstone_ws/src/m-explore-ros2/explore/src/frontier_search.cpp, costmap_tools.h):
      * start cell = nearestCell(): 8-neighbour BFS from the robot cell, first cell whose char value == FREE_SPACE (0), neighbour order nhood4 then the 4 diagonals
      * region BFS over nhood4 with  map[nbr] <= map[idx] && !visited ; any neighbour that is not entered is tested with isNewFrontierCell()
      * isNewFrontierCell: value == NO_INFORMATION (255), not flagged, and ANY 4-neighbour == FREE_SPACE (not necessarily in the region)
      * buildNewFrontier: 8-connected growth over such cells, size = 1 + added cells, accepted when size * resolution >= min_frontier_size
    The old tool required the unknown cell to be 4-adjacent to the visited region only and counted the component differently.
 2. Uses /global_costmap/costmap_raw (nav2_msgs/Costmap, the exact uint8 costmap that explore_lite reads) when it was recorded; OccupancyGrid fallback is
    translated back with Nav2's table (-1->255, 0->0, 99->253, 100->254, 1..98->1..252 monotone) which preserves every comparison the search uses.
 3. Inflation model (replaces the hard-coded 0.28 m / 'dist <= INFL' EDT test) follows nav2_costmap_2d::InflationLayer (Humble):
      cell_inflation_radius = max(0, ceil(inflation_radius / resolution))   (cellDistance)
      a cell at integer offset (dx,dy) from a LETHAL cell gets computeCost(hypot(dx,dy)) if hypot(dx,dy) <= cell_inflation_radius
      computeCost(d): 0 lethal at d==0 -> 254 ; d*res <= inscribed_radius -> 253 ; else (unsigned char)(252 * exp(-cost_scaling * (d*res - inscribed_radius)))
      cost of a cell = max over lethal cells
    Parameters are READ from the nav2 yaml (global_costmap resolution, robot_radius = inscribed radius of a circular footprint, inflation_radius,
    cost_scaling_factor), never hard-coded.
 4. The inflation model is VALIDATED on the recorded costmap itself (re-inflate its recorded lethal cells, compare the cost>0 / cost==0 masks cell by cell).
 5. Time alignment: replay timestamps are costmap header stamps (sim time); the recorded explorer events (/explore/status) are bag receive times converted to sim
    time through /clock; the robot cell uses the latest /tf map->base_footprint at the costmap message's bag receive time (the explorer uses the latest TF when its
    0.5 Hz planner timer fires). Resulting uncertainty: <= one planner period (2 s) + one costmap publish period.
 6. The old counterfactual ('remove memory-marked lethal cells that are not on the SLAM map') is NOT reproduced: /map was not recorded and layers are not
    separable, so it can not support any statement about the memory layer. Only the layer-independent replay and the inflation validation are done.

usage: PYTHONNOUSERSITE=1 python3 frontier_replay_v2.py <out.json> --nav2-yaml <yaml> <name=run_dir> [<name=run_dir> ...]
run with ROS sourced (/opt/ros/humble + capstone_ws/install/local_setup.bash for explore_lite_msgs)."""
import argparse, collections, json, math, sys
import numpy as np
import yaml
import rosbag2_py, rclpy.time, rclpy.duration, tf2_ros
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

FREE, NOINFO, LETHAL, INSCRIBED = 0, 255, 254, 253


# ---------------------------------------------------------------- footprint -> inscribed radius (Nav2 LayeredCostmap / footprint.cpp)
def sign0(x): return -1.0 if x < 0 else (0.0 if x == 0 else 1.0)


def inscribed_from_robot_radius(radius, padding):
    """makeFootprintFromRadius: 16 vertices on the circle; padFootprint: per-axis padding by sign0; calculateMinAndMaxDistances: min over vertex and edge distances."""
    pts = [(math.cos(2 * math.pi * i / 16) * radius, math.sin(2 * math.pi * i / 16) * radius) for i in range(16)]
    pts = [(x + sign0(x) * padding, y + sign0(y) * padding) for x, y in pts]
    best = float('inf')
    for i, (x0, y0) in enumerate(pts):
        x1, y1 = pts[(i + 1) % 16]; best = min(best, math.hypot(x0, y0))
        dx, dy = x1 - x0, y1 - y0; L2 = dx * dx + dy * dy
        t = 0.0 if L2 == 0 else max(0.0, min(1.0, -(x0 * dx + y0 * dy) / L2)); best = min(best, math.hypot(x0 + t * dx, y0 + t * dy))
    return best


# ---------------------------------------------------------------- Nav2 inflation (InflationLayer)
def cell_distance(world_dist, res):
    return int(max(0.0, math.ceil(world_dist / res)))


def compute_cost(d_cells, res, inscribed, scaling):
    if d_cells == 0:
        return LETHAL
    if d_cells * res <= inscribed:
        return INSCRIBED
    return int((INSCRIBED - 1) * math.exp(-1.0 * scaling * (d_cells * res - inscribed)))      # (unsigned char) truncation


def inflate(lethal, res, inflation_radius, inscribed, scaling):
    """lethal: bool array. Returns uint8 cost array with lethal=254 and the inflated ring costs (max over sources)."""
    R = cell_distance(inflation_radius, res)
    kern = {}
    for dy in range(-R, R + 1):
        for dx in range(-R, R + 1):
            d = math.hypot(dx, dy)
            if d <= R:
                kern[(dy, dx)] = compute_cost(d, res, inscribed, scaling)
    out = np.zeros(lethal.shape, np.uint8)
    H, W = lethal.shape
    ys, xs = np.nonzero(lethal)
    for (dy, dx), c in kern.items():
        yy, xx = ys + dy, xs + dx
        ok = (yy >= 0) & (yy < H) & (xx >= 0) & (xx < W)
        np.maximum.at(out, (yy[ok], xx[ok]), np.uint8(c))
    return out, R


# ---------------------------------------------------------------- explore_lite frontier search (exact)
def frontier_search(cm, robot_rc, res, min_frontier_size=0.35):
    """cm: uint8 array [H, W] (row = y). robot_rc = (row, col). Returns dict with the frontier list sizes in cells."""
    H, W = cm.shape
    flat = cm.ravel().astype(np.int32)
    n = H * W

    def nhood4(i):
        o = []
        if i % W > 0: o.append(i - 1)
        if i % W < W - 1: o.append(i + 1)
        if i >= W: o.append(i - W)
        if i < W * (H - 1): o.append(i + W)
        return o

    def nhood8(i):
        o = nhood4(i)
        if i % W > 0 and i >= W: o.append(i - 1 - W)
        if i % W > 0 and i < W * (H - 1): o.append(i - 1 + W)
        if i % W < W - 1 and i >= W: o.append(i + 1 - W)
        if i % W < W - 1 and i < W * (H - 1): o.append(i + 1 + W)
        return o

    pos = robot_rc[0] * W + robot_rc[1]
    if not (0 <= robot_rc[0] < H and 0 <= robot_rc[1] < W):
        return dict(error='robot outside costmap')
    # nearestCell
    seen = bytearray(n); q = collections.deque([pos]); seen[pos] = 1; start = None
    while q:
        i = q.popleft()
        if flat[i] == FREE:
            start = i; break
        for j in nhood8(i):
            if not seen[j]: seen[j] = 1; q.append(j)
    start_found = start is not None
    if start is None: start = pos
    visited = bytearray(n); frontier_flag = bytearray(n); q = collections.deque([start]); visited[start] = 1
    region = 1; fronts = []

    def is_new_frontier(i):
        if flat[i] != NOINFO or frontier_flag[i]: return False
        for j in nhood4(i):
            if flat[j] == FREE: return True
        return False

    while q:
        i = q.popleft()
        for nb in nhood4(i):
            if flat[nb] <= flat[i] and not visited[nb]:
                visited[nb] = 1; q.append(nb); region += 1
            elif is_new_frontier(nb):
                frontier_flag[nb] = 1
                size = 1; bq = collections.deque([nb])
                while bq:
                    k = bq.popleft()
                    for m in nhood8(k):
                        if is_new_frontier(m):
                            frontier_flag[m] = 1; size += 1; bq.append(m)
                if size * res >= min_frontier_size:
                    fronts.append(size)
    return dict(start_found=start_found, start_cell_dist_cheb=int(max(abs(start // W - robot_rc[0]), abs(start % W - robot_rc[1]))), region_cells=region,
                frontiers=len(fronts), frontier_sizes=sorted(fronts, reverse=True)[:8], robot_cell_value=int(flat[pos]))


# ---------------------------------------------------------------- bag helpers
def occ_to_char(arr):
    """OccupancyGrid values -> Nav2 char values (monotone, exact for -1/0/99/100)."""
    out = np.zeros(arr.shape, np.uint8)
    out[arr == -1] = NOINFO; out[arr == 99] = INSCRIBED; out[arr == 100] = LETHAL
    mid = (arr >= 1) & (arr <= 98); out[mid] = (1 + (251 * (arr[mid] - 1)) // 97).astype(np.uint8)   # Nav2 table: 1 + (97*(c-1))/251 inverted monotonically
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out'); ap.add_argument('--nav2-yaml', required=True); ap.add_argument('runs', nargs='+'); a = ap.parse_args()
    cfg = yaml.safe_load(open(a.nav2_yaml))['global_costmap']['global_costmap']['ros__parameters']
    infl = cfg['inflation_layer']; RES_CFG = float(cfg['resolution']); PAD = float(cfg.get('footprint_padding', 0.01))   # Nav2 default footprint_padding is 0.01 when not set
    INSC = inscribed_from_robot_radius(float(cfg['robot_radius']), PAD)
    INFL_R, SCALING = float(infl['inflation_radius']), float(infl['cost_scaling_factor'])
    min_frontier = 0.35
    print(f'nav2 yaml: resolution {RES_CFG} robot_radius {cfg["robot_radius"]} footprint_padding {PAD} -> inscribed radius {INSC:.5f} inflation_radius {INFL_R} cost_scaling {SCALING} -> cell_inflation_radius {cell_distance(INFL_R, RES_CFG)} cells = {cell_distance(INFL_R, RES_CFG) * RES_CFG:.2f} m')
    result = dict(params=dict(resolution=RES_CFG, robot_radius=float(cfg['robot_radius']), footprint_padding=PAD, footprint_padding_is_nav2_default=('footprint_padding' not in cfg), inscribed_radius=INSC, inflation_radius=INFL_R, cost_scaling_factor=SCALING, cell_inflation_radius_cells=cell_distance(INFL_R, RES_CFG), min_frontier_size=min_frontier,
                              nav2_yaml=a.nav2_yaml), runs={})
    for spec in a.runs:
        name, d = spec.split('=', 1)
        r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=d + '/bag', storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
        tm = {t.name: t.type for t in r.get_all_topics_and_types()}
        r.set_filter(rosbag2_py.StorageFilter(topics=['/tf', '/tf_static', '/clock', '/explore/status', '/global_costmap/costmap_raw', '/global_costmap/costmap']))
        use_raw = '/global_costmap/costmap_raw' in tm; topic = '/global_costmap/costmap_raw' if use_raw else '/global_costmap/costmap'
        buf = tf2_ros.BufferCore(rclpy.duration.Duration(seconds=3600.0)); clk = []; status = []; series = []; t_ref = None
        while r.has_next():
            tp, data, t = r.read_next()
            if tp in ('/tf', '/tf_static'):
                from tf2_msgs.msg import TFMessage
                for x in deserialize_message(data, TFMessage).transforms: (buf.set_transform_static if tp == '/tf_static' else buf.set_transform)(x, 'bag')
            elif tp == '/clock':
                from rosgraph_msgs.msg import Clock
                c = deserialize_message(data, Clock).clock; clk.append((t * 1e-9, c.sec + c.nanosec * 1e-9))
            elif tp == '/explore/status':
                m = deserialize_message(data, get_message(tm[tp])); status.append((t * 1e-9, str(m.status) if hasattr(m, 'status') else str(m)))
            elif tp == topic:
                m = deserialize_message(data, get_message(tm[tp]))
                if use_raw:
                    H, W = m.metadata.size_y, m.metadata.size_x; cm = np.array(m.data, np.uint8).reshape(H, W); res = m.metadata.resolution
                    ox, oy = m.metadata.origin.position.x, m.metadata.origin.position.y; st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
                else:
                    H, W = m.info.height, m.info.width; cm = occ_to_char(np.array(m.data, np.int16).reshape(H, W)); res = m.info.resolution
                    ox, oy = m.info.origin.position.x, m.info.origin.position.y; st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
                try:
                    tr = buf.lookup_transform_core('map', 'base_footprint', rclpy.time.Time())
                except Exception:
                    continue
                rc = (int((tr.transform.translation.y - oy) / res), int((tr.transform.translation.x - ox) / res))
                t_ref = t_ref if t_ref is not None else st
                f = frontier_search(cm, rc, res, min_frontier)
                if 'error' in f: continue
                f.update(t_sim=st, t_rel=round(st - t_ref, 2), bag_t=t * 1e-9, res=res)
                # validate the inflation model against this recorded costmap (cells recorded as lethal are the seeds)
                lethal = (cm == LETHAL); known = (cm != NOINFO)
                model, R = inflate(lethal, res, INFL_R, INSC, SCALING)
                rec_pos = (cm > 0) & known & (cm != NOINFO); mod_pos = model > 0
                f['infl'] = dict(recorded_pos=int(rec_pos.sum()), model_pos=int(mod_pos.sum()), recorded_pos_not_model=int((rec_pos & ~mod_pos).sum()), model_pos_not_recorded=int((mod_pos & known & (cm == 0)).sum()),
                                 value_mismatch_where_both=int(((model != cm) & mod_pos & rec_pos & (cm < LETHAL)).sum()))
                series.append(f)
        # clock mapping bag-time -> sim-time for the explorer events
        ck = np.array(clk) if clk else None

        def sim_of(bt):
            if ck is None: return None
            return float(np.interp(bt, ck[:, 0], ck[:, 1]))
        events = [dict(bag_t=bt, t_sim=sim_of(bt), t_rel=None if t_ref is None or sim_of(bt) is None else round(sim_of(bt) - t_ref, 2), status=s) for bt, s in status]
        zero = [x for x in series if x['frontiers'] == 0]
        run = dict(topic=topic, samples=len(series), first_zero_t_rel=zero[0]['t_rel'] if zero else None, zero_samples=len(zero), explore_status_events=events,
                   timeline=[(x['t_rel'], x['frontiers'], x['region_cells'], x['start_cell_dist_cheb']) for x in series[::max(1, len(series) // 20)]],
                   zero_series=[(x['t_rel'], x['region_cells']) for x in zero],
                   inflation_model_validation=dict(samples=len(series), max_recorded_pos_not_model=max(x['infl']['recorded_pos_not_model'] for x in series), max_model_pos_not_recorded=max(x['infl']['model_pos_not_recorded'] for x in series),
                                                   total_value_mismatch=sum(x['infl']['value_mismatch_where_both'] for x in series), total_recorded_pos=sum(x['infl']['recorded_pos'] for x in series)),
                   series=series)
        result['runs'][name] = run
        v = run['inflation_model_validation']
        print(f"{name}: topic {topic} samples {run['samples']} first replay-zero t_rel {run['first_zero_t_rel']} zero samples {run['zero_samples']} | recorded explore status events {[(e['t_rel'], e['status']) for e in events]}")
        print(f"   inflation model vs recorded costmap: recorded>0 not in model max {v['max_recorded_pos_not_model']}, model>0 where recorded==0 max {v['max_model_pos_not_recorded']}, value mismatches {v['total_value_mismatch']} of {v['total_recorded_pos']}")
    json.dump(result, open(a.out, 'w'), indent=1, default=lambda o: o.item() if hasattr(o, 'item') else str(o))


if __name__ == '__main__':
    main()
