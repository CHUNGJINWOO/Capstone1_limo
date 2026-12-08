#!/usr/bin/env python3
"""a1_synthetic_test.py - synthetic edge cases for the A1 diagnostic (fixed3) with fixed2 run side by side on identical hand-made state.

Each case builds the same memory cells + odom->base_footprint TF for a fixed2 and a fixed3 node (fake runtime of tools/a1_regression.py), calls tick()
once and checks
  * invariance: memory_points equal (all fields), status equal after removing `memory_block_points`, Gate view (real fixed2 cb_memory_status) equal
  * A1: points_in_approach_footprint == independent rectangle count of the published points; expected values per case (hand-computed below)
No ROS graph, no Gazebo. usage: source /opt/ros/humble/setup.bash; PYTHONNOUSERSITE=1 python3 tools/a1_synthetic_test.py <out.json>"""
import copy, json, math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import a1_regression as A                                                # loads fixed2 / fixed3 / Gate modules read-only
import rclpy.duration, tf2_ros
from geometry_msgs.msg import TransformStamped
from builtin_interfaces.msg import Time

RES = 0.05; NOW = 100.0; FP = (-0.19, 0.19, -0.14, 0.14)


def tf_at(core, t, x, y, yaw):
    m = TransformStamped(); m.header.frame_id = 'odom'; m.child_frame_id = 'base_footprint'; m.header.stamp = Time(sec=int(t), nanosec=int(round((t % 1) * 1e9)))
    m.transform.translation.x, m.transform.translation.y = x, y; m.transform.rotation.z, m.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2); core.set_transform(m, 'synthetic')


def cell(src='scan', hits=5, age=2.0, free=0): return dict(src=src, free=free, hits=hits, t_first=NOW - 10.0, t_hit=NOW - age, travel=0.0)


def run_case(name, cells, base=(0.0, 0.0, 0.0), in_base=True, tf_times=(NOW - 0.05,), scan_age=0.05, break_a1=False, expect=None):
    core = tf2_ros.BufferCore(rclpy.duration.Duration(seconds=3600.0)); clock = A.FClock(); clock.ns = int(NOW * 1e9)
    ov = dict(A.LAUNCH_OVERRIDES, publish_in_base_frame=in_base)
    n2, n3 = A.R2(ov, core, clock), A.R3(ov, core, clock)
    for t in tf_times: tf_at(core, t, *base)
    for n in (n2, n3): n.scan_t = NOW - scan_age; n.cells = copy.deepcopy(cells)
    if break_a1: n3.fp_test_vec = lambda *a: (_ for _ in ()).throw(RuntimeError('injected A1 failure'))
    n2.tick(); n3.tick()
    res = dict(case=name, checks={})
    p2 = {tp: m for tp, m in n2.pubs}; p3 = {tp: m for tp, m in n3.pubs}
    res['checks']['same_topics_published'] = sorted(p2) == sorted(p3)
    mp2, mp3 = p2.get('/collision_monitor/memory_points'), p3.get('/collision_monitor/memory_points')
    res['checks']['memory_points_equal'] = (mp2 == mp3) and (mp2 is None or bytes(mp2.data) == bytes(mp3.data))
    s2, s3 = p2['/collision_monitor/memory_status'].data, p3['/collision_monitor/memory_status'].data
    d2, d3 = json.loads(s2), json.loads(s3); a1 = d3.pop('memory_block_points', None)
    res['checks']['status_equal_without_a1'] = d2 == d3
    g2, g3 = A.GateView(), A.GateView(); res['checks']['gate_view_equal'] = g2.feed(s2, NOW) == g3.feed(s3, NOW)
    res['state'] = d2.get('state'); res['reason'] = d2.get('reason'); res['old_near_in_approach_footprint'] = (d2.get('near') or {}).get('in_approach_footprint'); res['old_blocked_by_memory'] = 'blocked_by_memory' in d2
    res['a1'] = a1
    if a1 is not None and 'error' not in a1 and mp3 is not None:
        real = [p for p in A.pc_xy(mp3) if abs(p[0]) < 50]
        if mp3.header.frame_id != 'base_footprint':                       # odom frame: transform with the same pose the node used
            bx, by, yaw = base; c, s = math.cos(yaw), math.sin(yaw); real = [((x - bx) * c + (y - by) * s, -(x - bx) * s + (y - by) * c) for x, y in real]
        inc, strict = A.count_inside(real, FP); res['independent_inclusive'] = inc; res['independent_strict'] = strict
        res['checks']['a1_equals_independent_count'] = a1['points_in_approach_footprint'] in (inc, strict) and (inc == strict or a1['points_within_boundary_band'] >= inc - strict)
    for k, v in (expect or {}).items():
        got = (a1 or {}).get(k) if k not in ('state', 'a1_present', 'old_near_in_approach_footprint') else (res['state'] if k == 'state' else (a1 is not None) if k == 'a1_present' else res['old_near_in_approach_footprint'])
        if k == 'blocking_src': got = sorted({c['src'] for c in (a1 or {}).get('blocking_cells', [])})
        if k == 'error_present': got = a1 is not None and 'error' in a1
        res['checks'][f'expect_{k}={v}'] = got == v
    res['pass'] = all(res['checks'].values()); return res


def ci(x, y): return (int(round(x / RES)), int(round(y / RES)))


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else None; R = []
    R.append(run_case('0 points: empty memory', {}, expect=dict(points_total=0, points_in_approach_footprint=0, approach_precheck_met_by_memory=False)))
    R.append(run_case('1 point inside, cell centre outside (corner cell 0.20,-0.15)', {ci(0.20, -0.15): cell()},
                      expect=dict(points_in_approach_footprint=1, cells_centre_inside=0, approach_precheck_met_by_memory=True, stopzone_rule_met_by_memory_if_same_polygon=False, old_near_in_approach_footprint=0)))
    R.append(run_case('2 points inside, cell centre outside (side cell 0,-0.15)', {ci(0.0, -0.15): cell()},
                      expect=dict(points_in_approach_footprint=2, approach_precheck_met_by_memory=True, stopzone_rule_met_by_memory_if_same_polygon=True, old_near_in_approach_footprint=0)))
    R.append(run_case('4 points inside, cell centre inside (0,-0.10)', {ci(0.0, -0.10): cell()}, expect=dict(points_in_approach_footprint=4, cells_centre_inside=1, old_near_in_approach_footprint=1)))
    R.append(run_case('boundary: 2 points exactly on x=+0.19 (base x -0.0025)', {ci(0.20, 0.0): cell()}, base=(-0.0025, 0.0, 0.0), expect=dict(points_within_boundary_band=2)))
    R.append(run_case('Depth-source cell inside (live)', {ci(0.0, -0.10): cell('depth', hits=3, age=0.2)}, expect=dict(points_in_approach_footprint=4, blocking_src=['depth'])))
    R.append(run_case('LiDAR + Depth cells inside', {ci(0.0, -0.10): cell('scan'), ci(0.05, 0.10): cell('depth', hits=4)}, expect=dict(points_in_approach_footprint=8, blocking_src=['depth', 'scan'])))
    rep1_base = (2.469, -0.590, 0.699)
    R.append(run_case('rep1-like pose/cell (odom 2.45,-0.80, yaw 0.699), base frame publish', {ci(2.45, -0.80): cell()}, base=rep1_base, expect=dict(points_in_approach_footprint=1, cells_centre_inside=0)))
    R.append(run_case('same, odom frame publish (publish_in_base_frame false)', {ci(2.45, -0.80): cell()}, base=rep1_base, in_base=False, expect=dict(points_in_approach_footprint=1, frame='odom')))
    R.append(run_case('far cell beyond max_range_m (not published)', {ci(1.5, 0.0): cell()}, expect=dict(points_total=0, points_in_approach_footprint=0)))
    R.append(run_case('TF missing -> BLOCKING, A1 absent', {ci(0.0, -0.10): cell()}, tf_times=(), expect=dict(state='BLOCKING', a1_present=False)))
    R.append(run_case('scan stale -> BLOCKING, A1 absent', {ci(0.0, -0.10): cell()}, scan_age=1.0, expect=dict(state='BLOCKING', a1_present=False)))
    R.append(run_case('old TF (3 s): node uses latest TF, A1 uses the same pose', {ci(0.0, -0.10): cell()}, tf_times=(NOW - 3.0,), expect=dict(points_in_approach_footprint=4)))
    R.append(run_case('unconfirmed cell, TTL expired (hits 1, 1.5 s) -> removed, 0', {ci(0.0, -0.10): cell(hits=1, age=1.5)}, expect=dict(points_in_approach_footprint=0)))
    R.append(run_case('unconfirmed cell, TTL not expired (hits 1, 0.5 s) -> still published, counted', {ci(0.0, -0.10): cell(hits=1, age=0.5)}, expect=dict(points_in_approach_footprint=4)))
    R.append(run_case('A1 failure injected -> error field, everything else unchanged', {ci(0.0, -0.10): cell()}, break_a1=True, expect=dict(error_present=True)))
    many = {ci(x * RES, y * RES): cell() for x in range(-20, 21) for y in range(-20, 21) if 0.25 < math.hypot(x * RES, y * RES) <= 1.15}
    R.append(run_case(f'stress: {len(many)} cells within 1.2 m, none inside', many, expect=dict(points_in_approach_footprint=0)))
    for r in R: print(('PASS' if r['pass'] else 'FAIL'), r['case'], '| a1:', None if r['a1'] is None else {k: r['a1'].get(k) for k in ('points_total', 'points_in_approach_footprint', 'points_within_boundary_band', 'approach_precheck_met_by_memory', 'compute_ms', 'error')}, '| old near.in_fp:', r['old_near_in_approach_footprint'], '| failed:', [k for k, v in r['checks'].items() if not v])
    print('cases', len(R), 'pass', sum(r['pass'] for r in R))
    if out: json.dump(R, open(out, 'w'), indent=1, default=str)


if __name__ == '__main__':
    main()
