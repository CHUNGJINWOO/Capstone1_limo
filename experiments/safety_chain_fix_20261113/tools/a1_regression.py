#!/usr/bin/env python3
"""a1_regression.py - A1 (point-based blocking report) regression: fixed2 vs fixed3 obstacle_memory_node on the SAME recorded inputs, in lockstep.

Both REAL node files are imported read-only and driven by the fake runtime of tools/memory_trace_offline_v2.py (recorded /clock, 20 Hz sim-time tick,
TF BufferCore filled in recorded order, /scan and /depth_obstacles/points through the node callbacks). Per tick it checks:
  INVARIANCE (acceptance: zero differences)
    * memory_points: every message field equal (generated __eq__: header stamp/frame_id, height/width, fields, steps, data bytes, is_dense).
      NOTE: rclpy serialize_message() of one and the same PointCloud2 is NOT byte-deterministic here (138/300 re-serializations differed in a
      scratch test), so CDR bytes are only reported as *_cdr_bytes_differ_info and are not an acceptance criterion
    * approach_footprint: every field equal (pub_footprint called every 0.2 s sim time for both)
    * memory_status: fixed3 string == fixed2 string with only `"memory_block_points": {...}` appended before the closing brace
    * internal state: cell dict and all counters equal
    * Safety Gate view: fixed2/nodes/stall_detector_node.py StallDetectorNode.cb_memory_status run on both strings -> identical
      (memory_status stream stamp/new-arrival, mem_state, mem_reason, mem_depth_age)
  A1 CORRECTNESS
    * independent count: fixed3's published PointCloud2 decoded and tested against the RECORDED /collision_monitor/approach_footprint polygon
      (axis-aligned rectangle check, inclusive and strict) == memory_block_points.points_in_approach_footprint
    * old report: ticks where points are inside but near.in_approach_footprint == 0
    * against the RECORDED bag: recorded memory_points matched by stamp (+-30 ms) to the replayed ones; where the point sets are identical the recorded
      inside-count must equal A1; where they differ the sample is classified 'replay_differs_from_record' (tool limit, not used as truth)
    * against the RECORDED monitor action: pre_cm != 0 while raw == 0 intervals vs A1 approach_precheck_met
  COST: per-tick wall time of fixed2 vs fixed3 tick(), A1 compute_ms, status size
Nothing under fixed/, fixed2/, baseline/ or the runs is modified.
usage: source /opt/ros/humble/setup.bash; PYTHONNOUSERSITE=1 python3 tools/a1_regression.py <bag_dir> <out.json>"""
import argparse, importlib.util, json, math, os, sys, time
import numpy as np
import rosbag2_py, rclpy.time, rclpy.duration, tf2_ros
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String

HERE = os.path.dirname(os.path.abspath(__file__)); WS = os.path.abspath(os.path.join(HERE, '..'))
NODE2 = os.path.join(WS, 'fixed2', 'nodes', 'obstacle_memory_node.py'); NODE3 = os.path.join(WS, 'fixed3', 'nodes', 'obstacle_memory_node.py')
GATE2 = os.path.join(WS, 'fixed2', 'nodes', 'stall_detector_node.py')
LAUNCH_OVERRIDES = dict(use_sim_time=True, scan_topic='/scan', base_frame='base_footprint', publish_in_base_frame=True, approach_footprint_topic='/collision_monitor/approach_footprint', depth_frame_x=0.12)


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path); m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m); return m


omn2 = load(NODE2, 'omn_fixed2'); omn3 = load(NODE3, 'omn_fixed3'); gate2 = load(GATE2, 'gate_fixed2')
import rclpy.node as _rn
_rn.Node.__init__ = lambda self, *a, **k: None                       # fake runtime (nodes are never spun)
omn2.tf2_ros.TransformListener = lambda *a, **k: None


class FTime:
    def __init__(self, ns): self.nanoseconds = int(ns)
    def to_msg(self):
        from builtin_interfaces.msg import Time
        return Time(sec=int(self.nanoseconds // 10 ** 9), nanosec=int(self.nanoseconds % 10 ** 9))


class FClock:
    def __init__(self): self.ns = 0
    def now(self): return FTime(self.ns)


class Cap:
    def __init__(self, topic, log): self.topic, self.log = topic, log
    def publish(self, msg): self.log.append((self.topic, msg))


class FLogger:
    def __init__(self, log): self.log = log
    def warn(self, m): self.log.append(('warn', m))
    def info(self, m): pass
    def error(self, m): self.log.append(('error', m))


class FParam:
    def __init__(self, v): self.value = v


class TFB:
    def __init__(self, core): self.core = core
    def lookup_transform(self, target, source, t): return self.core.lookup_transform_core(target, source, t)


def make_replay(mod):
    class Replay(mod.ObstacleMemory):
        def __init__(self, overrides, core, clock):
            self._defaults = {}; self._over = overrides; self._clock = clock; self.pubs = []; self.logs = []
            super().__init__()
            self.tfb = TFB(core)
        def declare_parameter(self, k, v): self._defaults[k] = v
        def get_parameter(self, k): return FParam(self._over.get(k, self._defaults[k]))
        def create_subscription(self, *a, **k): return None
        def create_publisher(self, msg_type, topic, *a, **k): return Cap(topic, self.pubs)
        def create_service(self, *a, **k): return None
        def create_timer(self, *a, **k): return None
        def get_clock(self): return self._clock
        def get_logger(self): return FLogger(self.logs)
    return Replay


R2, R3 = make_replay(omn2), make_replay(omn3)


class GateView:
    """runs the REAL fixed2 Gate callback cb_memory_status on a status string and returns what the Gate keeps from it"""
    def __init__(self): self.streams = {'memory_status': gate2.Stream('memory_status')}; self.t = 0.0; self.mem_state = None; self.mem_reason = ''; self.mem_depth_age = None
    def now_s(self): return self.t
    def feed(self, s, t):
        self.t = t; gate2.StallDetectorNode.cb_memory_status(self, String(data=s)); st = self.streams['memory_status']
        return (st.arr, st.stamp, st.new_arr, self.mem_state, self.mem_reason, self.mem_depth_age)


def rect_of(poly):
    xs = [p[0] for p in poly]; ys = [p[1] for p in poly]
    corners = {(round(x, 6), round(y, 6)) for x, y in poly}
    is_rect = len(poly) == 4 and corners == {(round(a, 6), round(b, 6)) for a in (min(xs), max(xs)) for b in (min(ys), max(ys))}
    return is_rect, (min(xs), max(xs), min(ys), max(ys))


def count_inside(pts, r):
    x0, x1, y0, y1 = r; inc = strict = 0
    for x, y in pts:
        if x0 <= x <= x1 and y0 <= y <= y1: inc += 1
        if x0 < x < x1 and y0 < y < y1: strict += 1
    return inc, strict


def pc_xy(msg): return [(float(p[0]), float(p[1])) for p in point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)]


def stats(v):
    v = np.asarray(v, dtype=float)
    return None if not len(v) else dict(n=int(len(v)), median=round(float(np.median(v)), 4), p99=round(float(np.percentile(v, 99)), 4), max=round(float(v.max()), 4), mean=round(float(v.mean()), 4))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument('bag'); ap.add_argument('out'); a = ap.parse_args()
    core = tf2_ros.BufferCore(rclpy.duration.Duration(seconds=3600.0)); clock = FClock()
    n2 = R2(LAUNCH_OVERRIDES, core, clock); n3 = R3(LAUNCH_OVERRIDES, core, clock); gv2, gv3 = GateView(), GateView()
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    tm = {t.name: t.type for t in r.get_all_topics_and_types()}
    keep = ['/tf', '/tf_static', '/clock', '/scan', '/depth_obstacles/points', '/collision_monitor/memory_points', '/collision_monitor/memory_status', '/collision_monitor/approach_footprint', '/cmd_vel_pre_cm', '/cmd_vel_raw', '/cmd_vel']
    r.set_filter(rosbag2_py.StorageFilter(topics=[k for k in keep if k in tm]))
    inv = dict(ticks=0, memory_points_msgs=0, memory_points_fields_differ=0, memory_points_cdr_bytes_differ_info=0, footprint_msgs=0, footprint_fields_differ=0, footprint_cdr_bytes_differ_info=0, status_msgs=0, status_prefix_differ=0, status_dict_differ=0,
               publication_sequence_differ=0, cells_differ_ticks=0, counters_differ_ticks=0, gate_view_differ=0, a1_key_missing_in_ok_state=0, a1_errors=0, a1_key_in_blocking_state=0)
    first_diff = []
    acc = dict(ticks_ok=0, independent_count_mismatch=0, boundary_equal_points=0, polygon_is_rect=None, ticks_points_inside=0, old_report_zero_while_points_inside=0, old_report_nonzero_while_no_points=0,
               a1_inside_hist={}, a1_precheck_met_ticks=0, a1_cells_centre_outside_but_points_inside=0, blocking_src={}, blocking_cls={})
    sim = None; t0 = None; next_tick = None; next_fp = None; fp_poly = None; rec_pts = []; rec_status = []; pre = []; raw = []
    replay_pts = []                      # (stamp, frame, pts, a1)
    tick2_ms = []; tick3_ms = []; a1_ms = []; status_len2 = []; status_len3 = []
    counters = ('scan_n', 'depth_n', 'scan_drop', 'depth_drop', 'noise_dropped', 'self_ignored', 'pose_jumps', 'operator_cleared', 'travel', 'last_scan_stamp', 'last_depth_stamp', 'scan_t', 'depth_t', 'range_min')

    def do_tick(t_sim):
        clock.ns = int(round(t_sim * 1e9)); k2, k3 = len(n2.pubs), len(n3.pubs)
        s = time.perf_counter(); n2.tick(); tick2_ms.append((time.perf_counter() - s) * 1e3)
        s = time.perf_counter(); n3.tick(); tick3_ms.append((time.perf_counter() - s) * 1e3)
        p2, p3 = n2.pubs[k2:], n3.pubs[k3:]; inv['ticks'] += 1
        if [x[0] for x in p2] != [x[0] for x in p3]: inv['publication_sequence_differ'] += 1; first_diff.append(('pub_seq', round(t_sim - t0, 2), [x[0] for x in p2], [x[0] for x in p3])); return
        if n2.cells != n3.cells: inv['cells_differ_ticks'] += 1; first_diff.append(('cells', round(t_sim - t0, 2)))
        if any(getattr(n2, c) != getattr(n3, c) for c in counters): inv['counters_differ_ticks'] += 1
        pts3 = None; a1 = None; stat3 = None
        for (tp, m2), (_, m3) in zip(p2, p3):
            if tp == '/collision_monitor/memory_points':
                inv['memory_points_msgs'] += 1
                eq = (m2 == m3) and bytes(m2.data) == bytes(m3.data)      # generated __eq__ compares every field (header, height/width, fields, steps, data, is_dense)
                if not eq:
                    inv['memory_points_fields_differ'] += 1; x2, x3 = pc_xy(m2), pc_xy(m3)
                    first_diff.append(('points', round(t_sim - t0, 2), dict(frame=(m2.header.frame_id, m3.header.frame_id), n=(len(x2), len(x3)), same_order=x2 == x3)))
                inv['memory_points_cdr_bytes_differ_info'] += int(serialize_message(m2) != serialize_message(m3))
                pts3 = (m3.header.stamp.sec + m3.header.stamp.nanosec * 1e-9, m3.header.frame_id, pc_xy(m3))
            elif tp == '/collision_monitor/memory_status':
                inv['status_msgs'] += 1; s2, s3 = m2.data, m3.data; status_len2.append(len(s2)); status_len3.append(len(s3))
                d2, d3 = json.loads(s2), json.loads(s3); a1 = d3.pop('memory_block_points', None); stat3 = (d2, a1)
                if d2 != d3: inv['status_dict_differ'] += 1; first_diff.append(('status_dict', round(t_sim - t0, 2), sorted(set(d2) ^ set(d3))))
                expect = s2 if a1 is None else s2[:-1] + ', "memory_block_points": ' + json.dumps(a1) + '}'
                if expect != s3: inv['status_prefix_differ'] += 1
                if gv2.feed(s2, t_sim) != gv3.feed(s3, t_sim): inv['gate_view_differ'] += 1
                if d2.get('state') == 'OK' and a1 is None: inv['a1_key_missing_in_ok_state'] += 1
                if d2.get('state') != 'OK' and a1 is not None: inv['a1_key_in_blocking_state'] += 1
                if a1 is not None and 'error' in a1: inv['a1_errors'] += 1
        if a1 is not None and 'error' not in a1 and pts3 is not None and stat3 is not None:
            d2 = stat3[0]; acc['ticks_ok'] += 1; a1_ms.append(a1['compute_ms'])
            if fp_poly is not None and pts3[1] == 'base_footprint':
                is_rect, rr = rect_of(fp_poly); acc['polygon_is_rect'] = is_rect
                real = [p for p in pts3[2] if abs(p[0]) < 50]                  # drop the far sentinel (100, 100)
                inc, strict = count_inside(real, rr); acc['boundary_equal_points'] += inc - strict
                if inc != a1['points_in_approach_footprint']: acc['independent_count_mismatch'] += 1; first_diff.append(('a1_count', round(t_sim - t0, 2), inc, a1['points_in_approach_footprint']))
            k = a1['points_in_approach_footprint']; acc['a1_inside_hist'][str(min(k, 3)) if k < 3 else '>=3'] = acc['a1_inside_hist'].get(str(min(k, 3)) if k < 3 else '>=3', 0) + 1
            old = (d2.get('near') or {}).get('in_approach_footprint', 0)
            if k >= 1: acc['ticks_points_inside'] += 1
            if k >= 1 and old == 0: acc['old_report_zero_while_points_inside'] += 1
            if k == 0 and old >= 1: acc['old_report_nonzero_while_no_points'] += 1
            if a1['approach_precheck_met_by_memory']: acc['a1_precheck_met_ticks'] += 1
            acc['a1_cells_centre_outside_but_points_inside'] += sum(1 for c in a1['blocking_cells'] if not c['centre_inside'])
            for c in a1['blocking_cells']: acc['blocking_src'][c['src']] = acc['blocking_src'].get(c['src'], 0) + 1; acc['blocking_cls'][c['cls']] = acc['blocking_cls'].get(c['cls'], 0) + 1
            replay_pts.append((pts3[0], pts3[1], pts3[2], a1))

    while r.has_next():
        topic, data, tb = r.read_next(); m = deserialize_message(data, get_message(tm[topic]))
        if topic == '/clock':
            sim = m.clock.sec + m.clock.nanosec * 1e-9
            if t0 is None: t0 = sim; next_tick = sim; next_fp = sim
            while next_tick <= sim:
                do_tick(next_tick); next_tick += 1.0 / 20.0
            while next_fp <= sim and n3.fp_pub is not None:
                clock.ns = int(round(next_fp * 1e9)); k2, k3 = len(n2.pubs), len(n3.pubs); n2.pub_footprint(); n3.pub_footprint(); inv['footprint_msgs'] += 1
                f2, f3 = n2.pubs[k2][1], n3.pubs[k3][1]; inv['footprint_fields_differ'] += int(f2 != f3)
                inv['footprint_cdr_bytes_differ_info'] += int(serialize_message(f2) != serialize_message(f3))
                next_fp += 0.2
            continue
        if t0 is None: continue
        clock.ns = int(round(sim * 1e9))
        if topic in ('/tf', '/tf_static'):
            for x in m.transforms: (core.set_transform_static if topic == '/tf_static' else core.set_transform)(x, 'bag')
        elif topic == '/scan': n2.on_scan(m); n3.on_scan(m)
        elif topic == '/depth_obstacles/points': n2.on_depth(m); n3.on_depth(m)
        elif topic == '/collision_monitor/memory_points': rec_pts.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.header.frame_id, pc_xy(m)))
        elif topic == '/collision_monitor/memory_status': rec_status.append((sim, json.loads(m.data)))
        elif topic == '/collision_monitor/approach_footprint': fp_poly = [(p.x, p.y) for p in m.polygon.points]
        elif topic == '/cmd_vel_pre_cm': pre.append((sim - t0, m.linear.x, m.angular.z))
        elif topic == '/cmd_vel_raw': raw.append((sim - t0, m.linear.x, m.angular.z))

    # ---- against the recorded run
    rec = dict(recorded_msgs=len(rec_pts), matched=0, identical_sets=0, identical_sets_count_equal=0, identical_sets_count_differ=0, replay_differs_from_record=0, differs_but_inside_count_equal=0,
               recorded_points_inside_msgs=0, recorded_old_status_zero_while_points_inside=0)
    rr = rect_of(fp_poly)[1] if fp_poly else None; rp_t = np.array([x[0] for x in replay_pts]) if replay_pts else np.zeros(0)
    st_t = np.array([t for t, _ in rec_status]) if rec_status else np.zeros(0)
    for st, fr, pts in rec_pts:
        real = [p for p in pts if abs(p[0]) < 50]; inc = count_inside(real, rr)[0] if rr else None
        if inc: rec['recorded_points_inside_msgs'] += 1
        if inc and len(st_t):
            s = rec_status[int(np.argmin(np.abs(st_t - st)))][1]
            if (s.get('near') or {}).get('in_approach_footprint', 0) == 0: rec['recorded_old_status_zero_while_points_inside'] += 1
        if not len(rp_t): continue
        k = int(np.argmin(np.abs(rp_t - st)))
        if abs(rp_t[k] - st) > 0.03: continue
        rec['matched'] += 1; sa = sorted((round(x, 4), round(y, 4)) for x, y in real); sb = sorted((round(x, 4), round(y, 4)) for x, y in replay_pts[k][2] if abs(x) < 50)
        a1n = replay_pts[k][3]['points_in_approach_footprint']
        if sa == sb:
            rec['identical_sets'] += 1; rec['identical_sets_count_equal' if inc == a1n else 'identical_sets_count_differ'] += 1
        else:
            rec['replay_differs_from_record'] += 1; rec['differs_but_inside_count_equal'] += int(inc == a1n)
    # ---- recorded monitor action vs A1
    def last_before(arr, keys, t):
        i = int(np.searchsorted(keys, t)) - 1; return arr[i] if i >= 0 else None
    raw_t = np.array([x[0] for x in raw]); met_t = [(x[0] - t0, x[3]['approach_precheck_met_by_memory']) for x in replay_pts]; met_keys = np.array([x[0] for x in met_t])
    mon = dict(pre_cm_nonzero=0, monitor_zeroed=0, monitor_zeroed_and_a1_met=0, monitor_zeroed_a1_not_met=0, monitor_passed_and_a1_met=0, monitor_passed_a1_not_met=0, event_times={})
    for t, vx, wz in pre:
        if abs(vx) < 1e-3 and abs(wz) < 1e-3: continue
        mon['pre_cm_nonzero'] += 1; rw = last_before(raw, raw_t, t) if len(raw) else None
        zeroed = rw is None or (t - rw[0] > 0.12) or (abs(rw[1]) < 1e-6 and abs(rw[2]) < 1e-6); mt = last_before(met_t, met_keys, t) if len(met_t) else None; met = bool(mt and mt[1])
        mon['monitor_zeroed'] += int(zeroed); key = ('monitor_zeroed' if zeroed else 'monitor_passed') + ('_and_a1_met' if met else '_a1_not_met'); mon[key] += 1
        if key in ('monitor_zeroed_a1_not_met', 'monitor_passed_and_a1_met'): mon['event_times'].setdefault(key, []).append(round(t, 2))
    out = dict(bag=a.bag, nodes={p: __import__('hashlib').sha256(open(p, 'rb').read()).hexdigest() for p in (NODE2, NODE3, GATE2)}, launch_overrides=LAUNCH_OVERRIDES, footprint_polygon_recorded=fp_poly,
               invariance=inv, first_differences=first_diff[:20], a1_vs_independent=acc, against_recording=rec, recorded_monitor_vs_a1=mon,
               cost=dict(tick_ms_fixed2=stats(tick2_ms), tick_ms_fixed3=stats(tick3_ms), tick_ms_delta_mean=round(float(np.mean(tick3_ms) - np.mean(tick2_ms)), 4) if tick2_ms else None,
                         a1_compute_ms=stats(a1_ms), status_bytes_fixed2=stats(status_len2), status_bytes_fixed3=stats(status_len3), note='offline wall time on this laptop, single process, both nodes alternating; not the live executor'))
    json.dump(out, open(a.out, 'w'), indent=1, default=lambda o: o.item() if hasattr(o, 'item') else str(o))
    print(a.bag); [print(' ', k, json.dumps(out[k])) for k in ('invariance', 'a1_vs_independent', 'against_recording', 'recorded_monitor_vs_a1', 'cost')]
    if first_diff: print('  first differences:', first_diff[:5])


if __name__ == '__main__':
    main()
