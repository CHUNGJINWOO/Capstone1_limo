#!/usr/bin/env python3
"""memory_trace_offline_v2.py - CORRECTED REPLACEMENT (separate copy) for tools/memory_trace_offline.py, which mirrored the OLD `fixed` rules (no min_hits, no TTL,
no self-observation filter, no stamp-monotonic check, no tick-driven drain) and therefore could not reproduce fixed2.

Instead of mirroring the rules, this tool RUNS THE REAL fixed2/nodes/obstacle_memory_node.py (imported read-only, never edited) with a fake runtime:
  * rclpy.node.Node.__init__ / tf2_ros.TransformListener are stubbed; parameters come from the node's own declare_parameter defaults + the launch overrides
    that office/office_limo_fixed2.launch.py passes (scan_topic /scan, base_frame base_footprint, publish_in_base_frame true, approach_footprint_topic, depth_frame_x 0.12, use_sim_time)
  * the node clock is the recorded /clock (sim time); tick() is called at 20 Hz of sim time (the node's own timer rate), /scan and /depth_obstacles/points are
    delivered through the node's own on_scan/on_depth callbacks at their recorded order; TF is inserted into a BufferCore as it was received, so 'TF at the stamp'
    availability / the 0.4 s retry behave like the live run (up to the 10 ms /clock granularity)
  * everything the node would publish is captured and compared with what the run actually recorded on /collision_monitor/memory_points and /memory_status
Outputs: reproduction statistics, a per-cell life-cycle log (created / hits / released by which rule) and, for chosen times, the cells around the robot classified by the node's
own classify(). Nothing under fixed/, fixed2/, baseline/ or the original runs is modified.
usage: PYTHONNOUSERSITE=1 python3 memory_trace_offline_v2.py <bag_dir> <out.json> [--times t1,t2,...] [--radius 0.35]   (ROS sourced: /opt/ros/humble + capstone underlay)"""
import argparse, importlib.util, json, math, os, sys
import numpy as np
import rosbag2_py, rclpy.time, rclpy.duration, tf2_ros
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs_py import point_cloud2

HERE = os.path.dirname(os.path.abspath(__file__))
NODE = os.path.abspath(os.path.join(HERE, '..', 'fixed2', 'nodes', 'obstacle_memory_node.py'))
RES = 0.05

# ---- load the real node module (read-only) and stub the ROS runtime pieces it touches in __init__
spec = importlib.util.spec_from_file_location('omn_fixed2', NODE); omn = importlib.util.module_from_spec(spec); spec.loader.exec_module(omn)
omn.Node.__init__ = lambda self, name='': None
omn.tf2_ros.TransformListener = lambda *a, **k: None
LAUNCH_OVERRIDES = dict(use_sim_time=True, scan_topic='/scan', base_frame='base_footprint', publish_in_base_frame=True, approach_footprint_topic='/collision_monitor/approach_footprint', depth_frame_x=0.12)


class FTime:
    def __init__(self, ns): self.nanoseconds = int(ns)
    def to_msg(self):
        from builtin_interfaces.msg import Time
        return Time(sec=int(self.nanoseconds // 10 ** 9), nanosec=int(self.nanoseconds % 10 ** 9))


class FClock:
    def __init__(self): self.ns = 0
    def now(self): return FTime(self.ns)


class Cap:
    def __init__(self, kind, log): self.kind, self.log = kind, log
    def publish(self, msg): self.log.append((self.kind, msg))


class FLogger:
    def __init__(self, log): self.log = log
    def warn(self, m): self.log.append(('warn', m))
    def info(self, m): pass
    def error(self, m): self.log.append(('error', m))


class FParam:
    def __init__(self, v): self.value = v


class TFB:
    def __init__(self, core): self.core = core
    def lookup_transform(self, target, source, time): return self.core.lookup_transform_core(target, source, time)


class Replay(omn.ObstacleMemory):
    def __init__(self, overrides):
        self._defaults = {}; self._over = overrides; self._clock = FClock(); self.pubs = []; self.logs = []
        super().__init__()
        self.core = tf2_ros.BufferCore(rclpy.duration.Duration(seconds=3600.0)); self.tfb = TFB(self.core)
        self.life = {}; self.deaths = []

    def declare_parameter(self, k, v): self._defaults[k] = v
    def get_parameter(self, k): return FParam(self._over.get(k, self._defaults[k]))
    def create_subscription(self, *a, **k): return None
    def create_publisher(self, msg_type, topic, *a, **k): return Cap(topic, self.pubs)
    def create_service(self, *a, **k): return None
    def create_timer(self, *a, **k): return None
    def get_clock(self): return self._clock
    def get_logger(self): return FLogger(self.logs)


def yaw_of(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def poly_contains(poly, x, y):
    inside = False; n = len(poly)
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1: inside = not inside
    return inside


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag'); ap.add_argument('out'); ap.add_argument('--times', default=''); ap.add_argument('--radius', type=float, default=0.35); a = ap.parse_args()
    want = sorted(float(x) for x in a.times.split(',') if x)
    n = Replay(LAUNCH_OVERRIDES); clock = n._clock
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    tm = {t.name: t.type for t in r.get_all_topics_and_types()}
    keep = ['/tf', '/tf_static', '/clock', '/scan', '/depth_obstacles/points', '/collision_monitor/memory_points', '/collision_monitor/memory_status', '/collision_monitor/approach_footprint', '/cmd_vel_pre_cm', '/cmd_vel_raw']
    missing = [k for k in keep if k not in tm]; r.set_filter(rosbag2_py.StorageFilter(topics=[k for k in keep if k in tm]))
    sim = None; t0 = None; next_tick = None; rec_pts = []; rec_status = []; fp_poly = None; pre = []; raw = []; snaps = []; wi = 0; gone_log = []

    def snapshot_cells(): return {c: dict(e) for c, e in n.cells.items()}

    def run_tick(t_sim):
        clock.ns = int(t_sim * 1e9); before = snapshot_cells(); noise0 = n.noise_dropped; npub0 = len(n.pubs)
        n.tick(); after = n.cells
        for c, e in after.items():                                         # life-cycle: creation and updates
            L = n.life.setdefault(c, dict(src=e['src'], t_first=round(t_sim - t0, 3), hits_max=0, t_last_hit=None, alive=True)); L['hits_max'] = max(L['hits_max'], e['hits']); L['t_last_hit'] = round(e['t_hit'] - t0, 3) if e['t_hit'] else None; L['alive'] = True
        gone = [c for c in before if c not in after]; noise_delta = n.noise_dropped - noise0
        ttl_cands = [c for c in gone if before[c]['hits'] < (n.p['min_hits_scan'] if before[c]['src'] == 'scan' else n.p['min_hits_depth']) and (clock.ns * 1e-9 - before[c]['t_hit']) > n.p['unconfirmed_ttl_s']]
        ttl_set = set(ttl_cands[:noise_delta])                           # the node's own counter says exactly how many cells the TTL rule removed in this tick
        for c in gone:
            e = before[c]
            why = 'ttl_unconfirmed(min_hits not reached)' if c in ttl_set else ('free_evidence(n_free reached)' if e['free'] >= (n.p['n_free_scan'] if e['src'] == 'scan' else n.p['n_free_depth']) - 1 else 'bound/keep_range/other')
            L = n.life.get(c, {}); L.update(alive=False, t_released=round(t_sim - t0, 3), released_by=why, hits_at_release=e['hits'], free_at_release=e['free'], lifetime_s=round(t_sim - e['t_first'], 3), age_since_last_hit_s=round(t_sim - e['t_hit'], 3)); n.deaths.append((c, dict(L, src=e['src'])))
        return n.pubs[npub0:]

    published = []                    # (t_sim, header stamp sec, points list) of what the replayed node published on memory_points
    status_pub = []                   # (t_sim, status dict)

    def after_tick(items, t_sim):
        for kind, msg in items:
            if kind == '/collision_monitor/memory_points':
                st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                pts = [(round(float(p[0]), 4), round(float(p[1]), 4)) for p in point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)]
                published.append((st, msg.header.frame_id, pts))
            elif kind == '/collision_monitor/memory_status':
                status_pub.append((t_sim, json.loads(msg.data)))

    def near_report(t_sim):
        base = n.tf(n.base, rclpy.time.Time())
        if base is None: return None
        rep = []
        for c, e in n.cells.items():
            if math.hypot(c[0] * RES - base[0], c[1] * RES - base[1]) <= a.radius:
                cl = n.classify(c, e, base, t_sim); L = n.life.get(c, {}); cl.update(cell_odom=[round(c[0] * RES, 3), round(c[1] * RES, 3)], t_first=L.get('t_first'), t_last_hit=round(e['t_hit'] - t0, 3), free=e['free'], hits=e['hits'], src=e['src'],
                                                                                      points_in_approach_footprint=sum(1 for dx in (-RES / 4, RES / 4) for dy in (-RES / 4, RES / 4) if n.in_footprint(*_to_base(c, dx, dy, base))))
                rep.append(cl)
        return dict(t_rel=round(t_sim - t0, 2), base_odom=[round(v, 3) for v in base], cells=sorted(rep, key=lambda x: x['dist']))

    def _to_base(c, dx, dy, base):
        bx, by, yaw = base; cs, sn = math.cos(yaw), math.sin(yaw); ex, ey = c[0] * RES + dx - bx, c[1] * RES + dy - by
        return ex * cs + ey * sn, -ex * sn + ey * cs

    n_tick = 0
    while r.has_next():
        topic, data, tb = r.read_next()
        m = deserialize_message(data, get_message(tm[topic]))
        if topic == '/clock':
            sim = m.clock.sec + m.clock.nanosec * 1e-9
            if t0 is None: t0 = sim; next_tick = sim
            while next_tick is not None and next_tick <= sim:                  # node timer: 20 Hz of sim time
                items = run_tick(next_tick); after_tick(items, next_tick); n_tick += 1
                while wi < len(want) and next_tick - t0 >= want[wi]:
                    snaps.append(near_report(next_tick)); wi += 1
                next_tick += 1.0 / float(n.get_parameter('rate_hz').value)
            continue
        if t0 is None: continue
        clock.ns = int(sim * 1e9)
        if topic in ('/tf', '/tf_static'):
            for x in m.transforms: (n.core.set_transform_static if topic == '/tf_static' else n.core.set_transform)(x, 'bag')
        elif topic == '/scan': n.on_scan(m)
        elif topic == '/depth_obstacles/points': n.on_depth(m)
        elif topic == '/collision_monitor/memory_points':
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            rec_pts.append((st, m.header.frame_id, [(round(float(p[0]), 4), round(float(p[1]), 4)) for p in point_cloud2.read_points(m, field_names=('x', 'y', 'z'), skip_nans=True)]))
        elif topic == '/collision_monitor/memory_status': rec_status.append((sim, json.loads(m.data)))
        elif topic == '/collision_monitor/approach_footprint': fp_poly = [(p.x, p.y) for p in m.polygon.points]
        elif topic == '/cmd_vel_pre_cm': pre.append((sim - t0, m.linear.x, m.angular.z))
        elif topic == '/cmd_vel_raw': raw.append((sim - t0, m.linear.x, m.angular.z))

    # ---- reproduction: replayed publications vs recorded memory_points (matched by header stamp within 30 ms; point sets compared exactly after rounding to 0.1 mm)
    pub_t = np.array([p[0] for p in published]); same = diff = unmatched = 0; examples = []; cnt_diff_sizes = []; diff_profile = []; within_one = 0
    for st, frame, pts in rec_pts:
        if len(pub_t) == 0: unmatched += 1; continue
        k = int(np.argmin(np.abs(pub_t - st)))
        if abs(pub_t[k] - st) > 0.03: unmatched += 1; continue
        a_, b_ = sorted(pts), sorted(published[k][2]); diff_profile.append((round(st - t0, 2), len(a_), len(b_), len(set(a_) - set(b_)), len(set(b_) - set(a_))))
        if a_ == b_: same += 1
        else:
            diff += 1; sa, sb = set(a_), set(b_); cnt_diff_sizes.append((len(a_), len(b_))); within_one += int(len(sa - sb) <= 4 and len(sb - sa) <= 4)
            if (len(examples) < 5 or abs((st - t0) - 40.0) < 0.06) and len(examples) < 12: examples.append(dict(t_rel=round(st - t0, 2), recorded_n=len(a_), replay_n=len(b_), only_recorded=sorted(sa - sb)[:6], only_replay=sorted(sb - sa)[:6]))
    rec_cells_n = np.array([s['cells'] for _, s in rec_status if 'cells' in s]); rep_cells_n = np.array([s['cells'] for _, s in status_pub if 'cells' in s])
    st_pub_t = np.array([t for t, _ in status_pub]); st_match = []; near_cmp = dict(both=0, equal_in_fp=0, equal_near_n=0)
    for t, s in rec_status:
        if len(st_pub_t) == 0: break
        k = int(np.argmin(np.abs(st_pub_t - t)))
        if abs(st_pub_t[k] - t) > 0.06: continue
        q = status_pub[k][1]; st_match.append((s.get('cells'), q.get('cells'), s.get('depth_cells'), q.get('depth_cells')))
        if 'near' in s and 'near' in q:
            near_cmp['both'] += 1; near_cmp['equal_in_fp'] += int(s['near'].get('in_approach_footprint') == q['near'].get('in_approach_footprint')); near_cmp['equal_near_n'] += int(s['near'].get('n') == q['near'].get('n'))
    stm = np.array(st_match, dtype=float) if st_match else np.zeros((0, 4))
    repro = dict(diff_profile_every_25=diff_profile[::25], stamp_ranges=dict(recorded_first_last=[rec_pts[0][0] - t0, rec_pts[-1][0] - t0] if rec_pts else None, replay_first_last=[published[0][0] - t0, published[-1][0] - t0] if published else None, t0=t0), recorded_memory_points_msgs=len(rec_pts), identical_point_sets=same, different=diff, different_but_within_one_cell_4_points=within_one, unmatched_in_time=unmatched, difference_examples=examples,
                 status_matched=len(st_match), status_cells_equal=int(np.sum(stm[:, 0] == stm[:, 1])) if len(stm) else 0, status_depth_cells_equal=int(np.sum(stm[:, 2] == stm[:, 3])) if len(stm) else 0,
                 status_cells_abs_diff_max=float(np.max(np.abs(stm[:, 0] - stm[:, 1]))) if len(stm) else None, near_status_compare=near_cmp, ticks_replayed=n_tick, missing_topics_in_bag=missing,
                 node_counters_end=dict(scan_processed=n.scan_n, depth_processed=n.depth_n, scan_dropped=n.scan_drop, depth_dropped=n.depth_drop, noise_dropped=n.noise_dropped, self_ignored=n.self_ignored, pose_jumps=n.pose_jumps),
                 recorded_counters_end={k: rec_status[-1][1].get(k) for k in ('scan_processed', 'depth_processed', 'scan_dropped', 'depth_dropped', 'noise_dropped', 'self_ignored', 'pose_jumps')} if rec_status else None)

    # ---- footprint points vs reported blocking vs monitor action (recorded data only)
    series = []
    if fp_poly:
        raw_t = np.array([x[0] for x in raw]); pre_t = np.array([x[0] for x in pre])
        for st, frame, pts in rec_pts[::5]:
            inside = sum(1 for p in pts if poly_contains(fp_poly, p[0], p[1]))
            series.append((round(st - t0, 2), inside))
        # blocked-by-monitor intervals: pre_cm non-zero while raw is zero (or absent for > 0.1 s)
        def last_before(arr, t):
            i = np.searchsorted([x[0] for x in arr], t) - 1; return arr[i] if i >= 0 else None
        blk = []; cur = None
        for t, vx, wz in pre:
            if abs(vx) < 1e-3 and abs(wz) < 1e-3: continue
            rr = last_before(raw, t)
            blocked = rr is None or (t - rr[0] > 0.12) or (abs(rr[1]) < 1e-6 and abs(rr[2]) < 1e-6)
            if blocked and cur is None: cur = [t, t]
            elif blocked: cur[1] = t
            elif cur is not None: blk.append(cur); cur = None
        if cur: blk.append(cur)
        blk = [[round(x, 2), round(y, 2)] for x, y in blk if y - x > 0.3]
    else: blk = []
    # recorded-status vs recorded points: how often the status says 'in_approach_footprint cells' differently from the number of published points inside
    cmp_rows = []
    if fp_poly and rec_status:
        stt = np.array([s for s, _ in rec_status])
        for st, frame, pts in rec_pts:
            k = int(np.argmin(np.abs(stt - (st + 0.0))))
            s = rec_status[k][1]; blk_n = (s.get('near') or {}).get('in_approach_footprint', 0)
            cmp_rows.append((sum(1 for p in pts if poly_contains(fp_poly, p[0], p[1])), blk_n, (s.get('blocked_by_memory') or {}).get('cells', 0), 'near' in s))
    first_in = next((t for t, k in series if k >= 1), None)
    cr = np.array(cmp_rows) if cmp_rows else np.zeros((0, 4)); cons = {}
    if len(cr):
        pin = cr[:, 0]; cells_status = cr[:, 1]
        cons = dict(messages=int(len(cr)), msgs_with_points_inside=int((pin >= 1).sum()), msgs_status_reports_blocking_cells=int((cells_status >= 1).sum()),
                    points_inside_but_status_zero=int(((pin >= 1) & (cells_status == 0)).sum()), status_blocking_but_no_points_inside=int(((pin == 0) & (cells_status >= 1)).sum()),
                    max_points_inside=int(pin.max()), max_status_blocking_cells=int(cells_status.max()))
    infp = []
    if fp_poly and rec_pts and published:
        for tw in want:
            kr = int(np.argmin([abs(x[0] - t0 - tw) for x in rec_pts])); kp = int(np.argmin([abs(x[0] - t0 - tw) for x in published]))
            infp.append(dict(t_rel=tw, recorded_points_inside_footprint=[p for p in rec_pts[kr][2] if poly_contains(fp_poly, *p)], replay_points_inside_footprint=[p for p in published[kp][2] if poly_contains(fp_poly, *p)]))
    life_summary = dict(cells_ever=len(n.life), depth_cells_ever=sum(1 for L in n.life.values() if L['src'] == 'depth'), released=len(n.deaths),
                        released_by={k: sum(1 for _, L in n.deaths if L.get('released_by') == k) for k in {L.get('released_by') for _, L in n.deaths}},
                        unconfirmed_ttl=dict(n=sum(1 for _, L in n.deaths if L.get('released_by', '').startswith('ttl')), max_age_since_last_hit_s=max([L['age_since_last_hit_s'] for _, L in n.deaths if L.get('released_by', '').startswith('ttl')] or [0]),
                                             by_src={k: sum(1 for _, L in n.deaths if L.get('released_by', '').startswith('ttl') and L.get('src') == k) for k in ('scan', 'depth')}, node_noise_dropped_counter=n.noise_dropped),
                        live_at_end=len(n.cells), live_depth_hits_below_min=[dict(cell=[c[0] * RES, c[1] * RES], hits=e['hits']) for c, e in n.cells.items() if e['src'] == 'depth' and e['hits'] < n.p['min_hits_depth']][:10],
                        live_scan_hits_below_min=[dict(cell=[c[0] * RES, c[1] * RES], hits=e['hits']) for c, e in n.cells.items() if e['src'] == 'scan' and e['hits'] < n.p['min_hits_scan']][:10])
    life_list = sorted(([dict(cell=[c[0] * RES, c[1] * RES], **L) for c, L in n.life.items() if L.get('alive') or L.get('hits_at_release', 0) >= 1]), key=lambda x: x['t_first'])
    json.dump(dict(bag=a.bag, node=NODE, node_sha256=__import__('hashlib').sha256(open(NODE, 'rb').read()).hexdigest(), launch_overrides=LAUNCH_OVERRIDES, params={k: n.p[k] for k in n.p},
                   reproduction=repro, footprint_polygon=fp_poly, points_inside_series_every5=series, monitor_blocked_intervals_pre_cm_nonzero_raw_zero=blk, first_recorded_point_inside_footprint_t=first_in, status_vs_points_consistency=cons, life_summary=life_summary,
                   snapshots=snaps, points_inside_footprint_at_times=infp, cell_life=life_list[:400], node_warnings=n.logs[:50]), open(a.out, 'w'), indent=1, default=lambda o: o.item() if hasattr(o, 'item') else str(o))
    print(a.bag)
    print('  reproduction:', {k: v for k, v in repro.items() if k not in ('difference_examples',)})
    print('  status vs points:', cons); print('  blocked intervals (pre_cm!=0 & raw==0, >0.3 s):', blk[:8]); print('  life:', life_summary)


if __name__ == '__main__':
    main()
