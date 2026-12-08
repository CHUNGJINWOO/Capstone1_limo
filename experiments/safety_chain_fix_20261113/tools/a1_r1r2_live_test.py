#!/usr/bin/env python3
"""a1_r1r2_live_test.py - live ROS 2 graph tests for R1 (approach `>=` vs StopZone `>` with 0/1/2 remembered points, footprint topic present/absent,
exact polygon-edge points) and R2 (memory node alive but /collision_monitor/memory_points not delivered). MOCK inputs only: the 'robot' is the
harness's simulated body, /cmd_vel is only a ROS topic. Reuses harness/safety_harness.py UNCHANGED (H.run, Sim, room, circ) and the REAL Humble
nav2_collision_monitor 1.1.20 binary, the variant's obstacle_memory_node.py, the fixed2 Gate, the baseline depth filter, rosbag2.

Remembered-point construction (no injection, the real memory node): a LiDAR-only pole is visible to the mock scan for wt 0..4 s and then disappears from
the scan while it stays physically present (a second, invisible obstacle entry, used only for the body-gap measurement). Its cells lie inside the LiDAR
blind band (< range_min 0.12 + free_margin 0.06 m from the laser), so the memory keeps them (BLIND_HELD). Positions were chosen offline so that exactly
0 / 1 / 2 published memory points fall inside the +-0.19 x +-0.14 rectangle. The robot is commanded from wt = 5 s.
Edge cases use tools/a1_r1r2_helper.py inject (exact float32 boundary points + float32 footprint), with the memory node output redirected to an unused topic.
R2 uses tools/a1_r1r2_helper.py relay between the memory node and the monitor.
usage: source /opt/ros/humble/setup.bash; PYTHONNOUSERSITE=1 python3 tools/a1_r1r2_live_test.py <run_id> [--domain 213] [--reps 3] [--only a,b] [--variants fixed2,fixed3]
Output: runs/<run_id>/<variant>/<scenario>_rep<k>/ (harness files + helper.jsonl + metrics.json) and runs/<run_id>/summary.json"""
import argparse, hashlib, json, math, os, signal, subprocess, sys, time
HERE = os.path.dirname(os.path.abspath(__file__)); WS = os.path.dirname(HERE)
ap = argparse.ArgumentParser(); ap.add_argument('run_id'); ap.add_argument('--domain', default='213'); ap.add_argument('--reps', type=int, default=3)
ap.add_argument('--only', default=''); ap.add_argument('--variants', default='fixed2,fixed3'); a = ap.parse_args()
os.environ['SAFETY_HARNESS_DOMAIN'] = a.domain; os.environ.setdefault('ROS_LOCALHOST_ONLY', '1')
sys.path.insert(0, os.path.join(WS, 'harness'))
import safety_harness as H                                                   # sets ROS_DOMAIN_ID from SAFETY_HARNESS_DOMAIN at import
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs_py import point_cloud2

V, W, T_CMD, T_HIDE, DUR = 0.15, 0.5, 5.0, 4.0, 9.0
UNUSED = '/collision_monitor/memory_points_unused'
F32 = lambda v: float(np.float32(v))
NEXT_OUT = lambda v: float(np.nextafter(np.float32(v), np.float32(np.sign(v) * np.inf)))   # first float32 farther from 0 than v


def pole(x, y):  # visible to the scan 0..T_HIDE (env: not used for the gap) + physically present and invisible for the whole run (gap measurement)
    return [H.circ(x, y, depth=False, life=(-99.0, T_HIDE), env=True), H.circ(x, y, scan=False, depth=False)]


POLES = {'N0': None, 'N1': (0.20, -0.15), 'N2': (0.105, -0.135)}
PROF = {'fwd': lambda t: (V, 0.0) if t >= T_CMD else (0.0, 0.0), 'rot': lambda t: (0.0, W) if t >= T_CMD else (0.0, 0.0)}
SC = {}
for nk, pp in POLES.items():
    for fp in ('fpON', 'fpOFF'):
        for ck in ('fwd', 'rot'):
            SC[f'R1_{nk}_{fp}_{ck}'] = dict(obstacles=H.room() + (pole(*pp) if pp else []), profile=PROF[ck], duration=DUR, depth_on=True,
                                           memory_params={} if fp == 'fpON' else {'approach_footprint_topic': ''},
                                           _expect_points=int(nk[1]), _fp=fp == 'fpON', _cmd=ck)
EDGE = {  # (points, footprint topic, expected monitor block under the crossing rule of in_footprint / Humble isPointInside, with float32 vertices)
    'E_rear_edge_fpON': ([(F32(-0.19), 0.0)], True),
    'E_rear_out_fpON': ([(NEXT_OUT(-0.19), 0.0)], True),
    'E_bottom_edge_fpON': ([(0.0, F32(-0.14))], True),
    'E_top_edge_fpON': ([(0.0, F32(0.14))], True),
    'E_bottom_in_fpON': ([(0.0, float(np.nextafter(np.float32(-0.14), np.float32(0.0))))], True),     # follow-up (out-of-sample for the disassembled rule)
    'E_top_out_fpON': ([(0.0, NEXT_OUT(0.14))], True),
    'E_front2_edge_fpOFF': ([(F32(0.19), 0.01), (F32(0.19), -0.01)], False),
    'E_front2_out_fpOFF': ([(NEXT_OUT(0.19), 0.01), (NEXT_OUT(0.19), -0.01)], False),
}
for k, (pts, fp) in EDGE.items():
    SC[k] = dict(obstacles=H.room(), profile=PROF['fwd'], duration=DUR, depth_on=True, memory_params={'output_topic': UNUSED, 'approach_footprint_topic': ''},
                 _inject=pts, _fp=fp, _cmd='fwd')
R2POLE = (0.24, -0.06)                                                     # cell (0.25, -0.05): blind, published points just OUTSIDE the rectangle
SC['R2_control'] = dict(obstacles=H.room() + pole(*R2POLE), profile=PROF['fwd'], duration=DUR, depth_on=True, memory_params={}, _cmd='fwd')
SC['R2a_points_miswired'] = dict(obstacles=H.room() + pole(*R2POLE), profile=PROF['fwd'], duration=DUR, depth_on=True, memory_params={'output_topic': UNUSED}, _cmd='fwd')
SC['R2b_points_cut_at_4p5s'] = dict(obstacles=H.room() + pole(*R2POLE), profile=PROF['fwd'], duration=DUR, depth_on=True,
                                    memory_params={'output_topic': '/collision_monitor/memory_points_src'}, _relay_cut=4.5, _cmd='fwd')


def inside_rect(x, y): return abs(x) <= 0.19 and abs(y) <= 0.14


def read_bag(path):
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    tm = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = ['/cmd_vel_pre_cm', '/cmd_vel_raw', '/cmd_vel', '/collision_monitor/memory_points', '/collision_monitor/memory_status', '/collision_monitor/approach_footprint', '/stall_detector/status_json']
    r.set_filter(rosbag2_py.StorageFilter(topics=[w for w in want if w in tm])); out = {w: [] for w in want}
    while r.has_next():
        tp, data, t = r.read_next(); m = deserialize_message(data, get_message(tm[tp])); t = t * 1e-9
        if tp == '/collision_monitor/memory_points': out[tp].append((t, m.header.frame_id, [(float(p[0]), float(p[1])) for p in point_cloud2.read_points(m, field_names=('x', 'y'), skip_nans=True)]))
        elif tp in ('/collision_monitor/memory_status', '/stall_detector/status_json'): out[tp].append((t, m.data))
        elif tp == '/collision_monitor/approach_footprint': out[tp].append((t, [(p.x, p.y) for p in m.polygon.points]))
        else: out[tp].append((t, m.linear.x, m.angular.z))
    return out


def metrics(r, sc, out_dir):
    m = H.M(r, sc); ev = r['ev']; b = read_bag(os.path.join(out_dir, 'bag'))
    pre = b['/cmd_vel_pre_cm']; t_ref = pre[0][0] if pre else None              # first pre_cm = harness wt 0 (bag clock = wall)
    wt = (lambda t: None) if t_ref is None else (lambda t: round(t - t_ref, 3))
    mp = [(wt(t), f, p) for t, f, p in b['/collision_monitor/memory_points']]
    def mem_in(lo, hi):
        v = [sum(1 for x, y in p if inside_rect(x, y)) for t, f, p in mp if t is not None and lo <= t <= hi and f == 'base_footprint']
        return dict(n_msgs=len(v), min=min(v) if v else None, max=max(v) if v else None, median=float(np.median(v)) if v else None)
    a1 = []
    for t, raw in b['/collision_monitor/memory_status']:
        try: j = json.loads(raw)
        except Exception: continue
        if 'memory_block_points' in j: a1.append((wt(t), j['memory_block_points']))
    def a1_in(lo, hi):
        v = [x for t, x in a1 if t is not None and lo <= t <= hi and 'error' not in x]
        if not v: return None
        return dict(n=len(v), points_in_fp=sorted({x['points_in_approach_footprint'] for x in v}), approach_met=sorted({x['approach_precheck_met_by_memory'] for x in v}),
                    stopzone_met=sorted({x['stopzone_rule_met_by_memory_if_same_polygon'] for x in v}), compute_ms_max=max(x['compute_ms'] for x in v))
    raw = [(wt(t), v, w) for t, v, w in b['/cmd_vel_raw']]; prn = [(wt(t), v, w) for t, v, w in pre]
    nz = lambda v, w: abs(v) > 1e-4 or abs(w) > 1e-4
    cmd_phase = [(t, v, w) for t, v, w in raw if t is not None and t >= T_CMD + 0.3]
    fp_msgs = b['/collision_monitor/approach_footprint']
    gate = []
    for t, s in b['/stall_detector/status_json']:
        try: gate.append((wt(t), json.loads(s).get('state')))
        except Exception: pass
    res = dict(pre_cmd_window=dict(memory_points_inside=mem_in(T_CMD - 0.6, T_CMD - 0.05), a1=a1_in(T_CMD - 0.6, T_CMD - 0.05)),
               cmd_window=dict(memory_points_inside=mem_in(T_CMD + 0.3, DUR), a1=a1_in(T_CMD + 0.3, DUR)),
               pre_cm_nonzero_msgs=sum(1 for t, v, w in prn if t is not None and t >= T_CMD and nz(v, w)),
               monitor_out_msgs_cmd_phase=len(cmd_phase), monitor_out_nonzero_cmd_phase=sum(1 for t, v, w in cmd_phase if nz(v, w)),
               monitor_out_max_abs_v=max((abs(v) for t, v, w in cmd_phase), default=0.0), monitor_out_max_abs_w=max((abs(w) for t, v, w in cmd_phase), default=0.0),
               robot_moved=m.moved_between(T_CMD, DUR), min_gap_m=round(r['mingap'], 4), contact_or_overrun=bool(r['mingap'] <= 0.0),
               approach_footprint_msgs=len(fp_msgs), approach_footprint_last=fp_msgs[-1][1] if fp_msgs else None,
               gate_states=sorted({s for t, s in gate if s}), gate_state_at_end=gate[-1][1] if gate else None, gate_nonnormal_after_cmd=sorted({s for t, s in gate if t is not None and t >= T_CMD and s != 'NORMAL'}))
    res['blocked'] = bool(res['pre_cm_nonzero_msgs'] > 0 and res['monitor_out_nonzero_cmd_phase'] == 0 and res['robot_moved'] < 0.01)
    return res


def sha(p): return hashlib.sha256(open(p, 'rb').read()).hexdigest()


def main():
    variants = a.variants.split(','); names = [n for n in SC if not a.only or any(n.startswith(o) for o in a.only.split(','))]
    root = os.path.join(WS, 'runs', a.run_id); os.makedirs(root, exist_ok=True)
    meta = dict(run_id=a.run_id, domain=a.domain, started=time.strftime('%Y-%m-%dT%H:%M:%S%z'), reps=a.reps, variants=variants, scenarios=names,
                sources={os.path.relpath(p, WS): sha(p) for p in [os.path.join(WS, x) for x in ('fixed2/nodes/obstacle_memory_node.py', 'fixed3/nodes/obstacle_memory_node.py',
                         'fixed2/nodes/stall_detector_node.py', 'fixed2/config/collision_monitor_limo.yaml', 'harness/safety_harness.py', 'tools/a1_r1r2_helper.py', 'tools/a1_r1r2_live_test.py')]},
                cm_binary=sha(H.CM_BIN), geometry=dict(poles=POLES, r2_pole=R2POLE, t_hide=T_HIDE, t_cmd=T_CMD, duration=DUR, v=V, w=W, edge={k: v[0] for k, v in EDGE.items()}))
    json.dump(meta, open(os.path.join(root, 'meta.json'), 'w'), indent=1)
    rows = {}
    for rep in range(1, a.reps + 1):
        for name in names:
            for variant in variants:
                sc = SC[name]; out = os.path.join(root, variant, f'{name}_rep{rep}')
                if os.path.exists(out): sys.exit(f'{out} exists, refusing to overwrite')
                os.makedirs(out); helper = None; hl = os.path.join(out, 'helper.jsonl')
                if '_inject' in sc:
                    cmd = [sys.executable, os.path.join(HERE, 'a1_r1r2_helper.py'), 'inject', '--log', hl, '--points=' + ';'.join(f'{x!r},{y!r}' for x, y in sc['_inject'])] + (['--footprint'] if sc['_fp'] else [])   # '=' form: a value starting with '-0.19' is otherwise parsed as an option
                    helper = subprocess.Popen(cmd, stdout=open(os.path.join(out, 'helper.log'), 'w'), stderr=subprocess.STDOUT, start_new_session=True, env=H.node_env())
                elif '_relay_cut' in sc:
                    cmd = [sys.executable, os.path.join(HERE, 'a1_r1r2_helper.py'), 'relay', '--log', hl, '--cut-s', str(sc['_relay_cut'])]
                    helper = subprocess.Popen(cmd, stdout=open(os.path.join(out, 'helper.log'), 'w'), stderr=subprocess.STDOUT, start_new_session=True, env=H.node_env())
                try:
                    r = H.run(name, sc, variant, out, bag=True)
                finally:
                    if helper is not None:
                        try: os.killpg(helper.pid, signal.SIGKILL)
                        except Exception: pass
                res = metrics(r, sc, out); res.update(variant=variant, scenario=name, rep=rep)
                json.dump(res, open(os.path.join(out, 'metrics.json'), 'w'), indent=1)
                rows[f'{variant}/{name}_rep{rep}'] = res
                print(variant, name, rep, json.dumps({k: res[k] for k in ('blocked', 'robot_moved', 'min_gap_m', 'monitor_out_nonzero_cmd_phase', 'pre_cm_nonzero_msgs', 'approach_footprint_msgs', 'gate_nonnormal_after_cmd')}),
                      '| mem_in_pre', res['pre_cmd_window']['memory_points_inside'], '| a1_pre', res['pre_cmd_window']['a1'], flush=True)
                json.dump(rows, open(os.path.join(root, 'summary.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
