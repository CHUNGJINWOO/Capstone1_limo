#!/usr/bin/env python3
"""a1_live_graph_test.py - live ROS 2 graph check of fixed3 (A1) next to fixed2 with MOCK inputs only (no robot, no motor: the 'robot' is the harness's
simulated body; /cmd_vel is only a ROS topic here). Reuses harness/safety_harness.py unchanged (its run(), Sim, scenario helpers).

Real processes per run: the Humble nav2_collision_monitor binary + lifecycle manager, the variant's obstacle_memory_node.py, the fixed2 Gate
(stall_detector_node.py, same file for both variants), the baseline depth filter, rosbag2 recorder. Mock: /scan, /scan_slam, depth cloud, odom, TF, Nav2 goal status.

Scenarios (each run for fixed2 and fixed3 with the same mock inputs):
  approach_pole   robot drives 0.15 m/s toward a thin LiDAR-only pole 1.5 m ahead; the monitor must stop it (A1 count goes 0 -> >=1 on the way)
  memory_hung     same, obstacle_memory_node SIGSTOPped at t=2 s (stale/dropout of memory_status + memory_points)
  memory_killed   same, SIGKILLed at t=2 s
usage: source /opt/ros/humble/setup.bash; PYTHONNOUSERSITE=1 python3 tools/a1_live_graph_test.py <run_id> [--domain N]
Output: runs/<run_id>/<variant>/<scenario>/{events.jsonl,bag,logs,...}; summary runs/<run_id>/live_summary.json"""
import argparse, json, os, sys, time
HERE = os.path.dirname(os.path.abspath(__file__)); WS = os.path.dirname(HERE)
ap = argparse.ArgumentParser(); ap.add_argument('run_id'); ap.add_argument('--domain', default='194'); ap.add_argument('--only', default='')
a = ap.parse_args()
os.environ['SAFETY_HARNESS_DOMAIN'] = a.domain; os.environ.setdefault('ROS_LOCALHOST_ONLY', '1')
sys.path.insert(0, os.path.join(WS, 'harness'))
import safety_harness as H

V = 0.15
SC = {
    'approach_pole': dict(obstacles=H.room() + [H.circ(1.5, 0.0, depth=False)], profile=H.fwd(V), duration=16, what='drive towards a thin pole 1.5 m ahead'),
    # thin pole 0.30 m ahead is visible to the LiDAR for the first 4 s only (then removed from the mock scan); the robot is commanded forward from t=5 s.
    # What remains in front of the body is only the REMEMBERED cell: the monitor's decision is then driven by memory_points (+ approach footprint) alone.
    'single_memory_point': dict(obstacles=H.room() + [H.circ(0.30, 0.0, depth=False, life=(0.0, 4.0))], profile=lambda t: (V, 0.0) if t >= 5.0 else (0.0, 0.0), duration=14, what='remembered point only, live LiDAR no longer sees it'),
    'memory_hung': dict(obstacles=H.room() + [H.circ(1.5, 0.0, depth=False)], profile=H.fwd(V), duration=13, signals=[('obstacle_memory', 2.0, 'STOP')], what='memory node SIGSTOP at t=2 s'),
    'memory_killed': dict(obstacles=H.room() + [H.circ(1.5, 0.0, depth=False)], profile=H.fwd(V), duration=13, signals=[('obstacle_memory', 2.0, 'KILL')], what='memory node SIGKILL at t=2 s'),
}
rows = {}
for name, sc in SC.items():
    if a.only and name not in a.only.split(','): continue
    for variant in ('fixed2', 'fixed3'):
        out = os.path.join(WS, 'runs', a.run_id, variant, name)
        if os.path.exists(out): sys.exit(f'{out} exists, refusing to overwrite')
        os.makedirs(out)
        r = H.run(name, sc, variant, out, bag=True); m = H.M(r, sc)
        ev = r['ev']; st = [(e['t'], e['raw']) for e in ev if e['k'] == 'mem_status']
        parsed, bad = [], 0
        for t, raw in st:
            try: parsed.append((t, json.loads(raw)))
            except Exception: bad += 1
        a1 = [(t, j['memory_block_points']) for t, j in parsed if 'memory_block_points' in j]
        first_in = next((t for t, b in a1 if b.get('points_in_approach_footprint', 0) >= 1), None)
        first_zero_cmd = next((e['t'] for e in ev if e['k'] == 'cm_out' and first_in is not None and e['t'] >= first_in and abs(e['v']) < 1e-6 and abs(e['w']) < 1e-6), None)
        stop_after = m.robot_stop_after(2.0 if sc.get('signals') else 0.0)
        rows[f'{variant}/{name}'] = dict(
            status_msgs=len(st), json_parse_errors=bad, last_status_keys=sorted(parsed[-1][1].keys()) if parsed else None,
            a1_present_msgs=len(a1), a1_error_msgs=sum(1 for _, b in a1 if 'error' in b), first_status_state=parsed[0][1].get('state') if parsed else None,
            states_seen=sorted({j.get('state') for _, j in parsed}), max_points_in_approach=max((b.get('points_in_approach_footprint', 0) for _, b in a1), default=None),
            first_a1_inside_t=first_in, monitor_first_zero_after_first_inside_t=first_zero_cmd, a1_compute_ms_max=max((b.get('compute_ms', 0) for _, b in a1), default=None),
            status_bytes_max=max((len(raw) for _, raw in st), default=None), mingap_m=round(r['mingap'], 3), robot_at_rest_after_s=stop_after, final_pose=[round(x, 3) for x in r['pose']],
            gate_states=sorted({s[1] for s in m.states if s[1]}))
        print(variant, name, json.dumps(rows[f'{variant}/{name}']), flush=True)
json.dump(rows, open(os.path.join(WS, 'runs', a.run_id, 'live_summary.json'), 'w'), indent=1)
