#!/usr/bin/env python3
"""r1r2_gate_live_test.py - live mock-graph tests of R1 (approach footprint), R2 (memory_points delivery) and the Gate fault bookkeeping
(STALL_LATCHED / SENSOR_TIMEOUT / reset / Gate restart, with a REAL rclpy NavigateToPose mock action server) for fixed2, fixed3 and a CANDIDATE Gate.
MOCK inputs only (harness simulated body; /cmd_vel is a ROS topic). Real processes: Humble nav2_collision_monitor 1.1.20 + lifecycle manager,
obstacle_memory_node.py (fixed2 or fixed3), stall_detector_node.py (fixed2 or the candidate), baseline depth filter, rosbag2.
harness/safety_harness.py is NOT modified: H.pick / H.gate_params / Sim methods are wrapped in THIS process only.
Variants:  fixed2 | fixed3 (= fixed2 Gate + A1 memory node) | proto_off (candidate Gate, every new switch OFF) | proto (candidate Gate, switches ON)
           The candidate Gate file is given with --proto-gate (kept outside the repository variants until a fixed4 is approved).
usage: source /opt/ros/humble/setup.bash; PYTHONNOUSERSITE=1 python3 tools/r1r2_gate_live_test.py <run_id> --proto-gate <file> [--domain 214] [--reps 2] [--only ..] [--variants ..]"""
import argparse, hashlib, json, math, os, signal, subprocess, sys, time
HERE = os.path.dirname(os.path.abspath(__file__)); WS = os.path.dirname(HERE)
ap = argparse.ArgumentParser(); ap.add_argument('run_id'); ap.add_argument('--proto-gate', required=True); ap.add_argument('--domain', default='214'); ap.add_argument('--reps', type=int, default=2)
ap.add_argument('--only', default=''); ap.add_argument('--variants', default='fixed2,fixed3,proto_off,proto')
ap.add_argument('--cand-param', action='append', default=[], help='k=json added to the candidate switches (e.g. approach_check_input_topic="/cmd_vel_pre_cm")'); a = ap.parse_args()
os.environ['SAFETY_HARNESS_DOMAIN'] = a.domain; os.environ.setdefault('ROS_LOCALHOST_ONLY', '1')
sys.path.insert(0, os.path.join(WS, 'harness'))
import safety_harness as H
import numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import Float64
PROTO = os.path.abspath(a.proto_gate)

# ------------------------------------------------------------------ in-process wrappers (harness file untouched)
_pick, _gp = H.pick, H.gate_params
def pick(variant, rel):
    if variant in ('proto', 'proto_off'):
        return PROTO if rel == 'nodes/stall_detector_node.py' else _pick('fixed3', rel)
    return _pick(variant, rel)
CAND_ON = {'stall_is_fault': True, 'epoch_per_episode': True, 'capture_goals_while_faulted': True, 'approach_polygon_topic': '/polygon_approach',
           'memory_points_topic': '/collision_monitor/memory_points', 'a1_crosscheck_hold_sec': 0.15, 'goals_active_at_boot_are_fault_goals': True}
CAND_ON.update({kv.split('=', 1)[0]: json.loads(kv.split('=', 1)[1]) for kv in a.cand_param})
def gate_params(variant, depth_on, sc):
    p = _gp('fixed3' if variant in ('proto', 'proto_off') else variant, depth_on, sc)
    if variant == 'proto': p.update(CAND_ON)
    p.update(sc.get('_gate_extra', {}))
    return p
H.pick, H.gate_params = pick, gate_params
_init, _step, _pub_goal = H.Sim.__init__, H.Sim.step, H.Sim.pub_goal
def sim_init(s, sc):
    _init(s, sc); s.p_wt = s.create_publisher(Float64, '/harness/wt', 10)
def sim_step(s):
    before = list(s.pose); _step(s); st = s.sc.get('_stall')
    if st and st[0] <= s.wt() < st[1]: s.pose[0], s.pose[1] = before[0], before[1]       # body blocked, wheels keep turning (wheel odom = commanded speed)
    if s.n % 5 == 0: s.p_wt.publish(Float64(data=float(s.wt())))
def sim_pub_goal(s):
    if not s.sc.get('_mock_nav'): _pub_goal(s)                                         # with the mock action server the REAL status topic is used
H.Sim.__init__, H.Sim.step, H.Sim.pub_goal = sim_init, sim_step, sim_pub_goal

V, W, T_CMD, T_HIDE = 0.15, 0.5, 5.0, 4.0
UNUSED = '/collision_monitor/memory_points_unused'; MP = '/collision_monitor/memory_points'; FP = '/collision_monitor/approach_footprint'
MEM_BASE = {'publish_in_base_frame': True, 'approach_footprint_topic': FP}
def pole(x, y): return [H.circ(x, y, depth=False, life=(-99.0, T_HIDE), env=True), H.circ(x, y, scan=False, depth=False)]
PROF = {'fwd': lambda t: (V, 0.0) if t >= T_CMD else (0.0, 0.0), 'rot': lambda t: (0.0, W) if t >= T_CMD else (0.0, 0.0), 'silent': lambda t: None}
POLES = {'N0': None, 'N1': (0.20, -0.15), 'N2': (0.105, -0.135)}
SC = {}
# ---- R1: approach footprint ok / missing / late (starts at 6.0) / cut (stops at 6.0)
for nk, pp in POLES.items():
    for fp in ('ok', 'missing', 'late6', 'cut6'):
        for ck in ('fwd', 'rot'):
            mem = dict(MEM_BASE); helpers = []
            if fp == 'missing': mem['approach_footprint_topic'] = ''
            if fp in ('late6', 'cut6'): mem['approach_footprint_topic'] = FP + '_src'; helpers = [f"relay:footprint:{FP}_src:{FP}:{'late' if fp == 'late6' else 'cut'}:6.0"]
            SC[f'R1_{nk}_{fp}_{ck}'] = dict(obstacles=H.room() + (pole(*pp) if pp else []), profile=PROF[ck], duration=9.0, memory_params=mem, _helpers=helpers, _event_t=6.0 if fp in ('late6', 'cut6') else T_CMD)
# ---- R2: memory_points delivery (pole whose remembered cell is the only evidence once the LiDAR stops seeing it)
R2P = (0.24, -0.06)
SC['R2_ok'] = dict(obstacles=H.room() + pole(*R2P), profile=PROF['fwd'], duration=9.0, memory_params=dict(MEM_BASE), _event_t=T_CMD)
SC['R2_miswired'] = dict(obstacles=H.room() + pole(*R2P), profile=PROF['fwd'], duration=9.0, memory_params=dict(MEM_BASE, output_topic=UNUSED), _event_t=T_CMD)
SC['R2_cut4p5'] = dict(obstacles=H.room() + pole(*R2P), profile=PROF['fwd'], duration=9.0, memory_params=dict(MEM_BASE, output_topic=MP + '_src'), _helpers=[f'relay:points:{MP}_src:{MP}:cut:4.5'], _event_t=4.5)
SC['R2_freeze4p5'] = dict(obstacles=H.room() + pole(*R2P), profile=PROF['fwd'], duration=9.0, memory_params=dict(MEM_BASE, output_topic=MP + '_src'), _helpers=[f'relay:points:{MP}_src:{MP}:freeze:4.5'], _event_t=4.5)
SC['R2_cut_while_driving'] = dict(obstacles=H.room(), profile=PROF['fwd'], duration=9.0, memory_params=dict(MEM_BASE, output_topic=MP + '_src'), _helpers=[f'relay:points:{MP}_src:{MP}:cut:6.0'], _event_t=6.0)
SC['R2_freeze_while_driving'] = dict(obstacles=H.room(), profile=PROF['fwd'], duration=9.0, memory_params=dict(MEM_BASE, output_topic=MP + '_src'), _helpers=[f'relay:points:{MP}_src:{MP}:freeze:6.0'], _event_t=6.0)
SC['R2_empty_cloud_normal'] = dict(obstacles=H.room(), profile=PROF['fwd'], duration=9.0, memory_params=dict(MEM_BASE, output_topic=MP + '_src'), _helpers=[f'relay:points:{MP}_src:{MP}:empty:-99'], _event_t=T_CMD)
SC['R2_monitor_topic_drift'] = dict(obstacles=H.room() + pole(*R2P), profile=PROF['fwd'], duration=9.0, memory_params=dict(MEM_BASE), _event_t=T_CMD,
                                    cm_set={'memory': '{type: pointcloud, topic: /collision_monitor/memory_points_other, min_height: 0.0, max_height: 0.5, enabled: true}'})
# ---- Gate bookkeeping with the mock Nav2 action server (goals: v,w; controller publishes /cmd_vel_pre_cm while a goal executes)
G1 = {'t': 1.0, 'goal': {'v': V, 'w': 0.0}}
def gsc(sched, dur=12.0, **kw): return dict(obstacles=H.room(), profile=PROF['silent'], duration=dur, memory_params=dict(MEM_BASE), _mock_nav=True, _helpers=['nav:' + json.dumps(sched)], **kw)
SC['G_normal'] = gsc([G1], dur=10.0, _event_t=1.0)
SC['G_stall_reset'] = gsc([G1, {'t': 7.0, 'reset': True}, {'t': 8.0, 'pause': 1.0}], _stall=(3.0, 6.0), _event_t=3.0, _reset_t=7.0, _pause_t=8.0)
SC['G_sensor_reset'] = gsc([G1, {'t': 7.0, 'reset': True}, {'t': 8.0, 'pause': 1.0}], f4_cut=lambda t: 3.0 <= t < 4.5, _event_t=3.0, _reset_t=7.0, _pause_t=8.0)
SC['G_sensor_newgoal_reset'] = gsc([G1, {'t': 5.5, 'goal': {'v': V, 'w': 0.0}}, {'t': 7.0, 'reset': True}, {'t': 8.0, 'pause': 1.0}], f4_cut=lambda t: 3.0 <= t < 4.5, _event_t=3.0, _reset_t=7.0, _pause_t=8.0)
SC['G_restart'] = dict(gsc([G1, {'t': 8.0, 'pause': 1.0}], f4_cut=lambda t: 3.0 <= t < 4.5, _event_t=3.0, _pause_t=8.0), _restart=(6.0, 6.5))

# ------------------------------------------------------------------ predictions (written BEFORE the runs)
def predict(name, variant):
    cand = variant == 'proto'
    if name.startswith('R1_'):
        _, nk, fp, ck = name.split('_'); n = int(nk[1])
        if fp == 'cut6': return dict(measure='monitor behaviour after the footprint stops (keeps the last one?)')
        if cand and fp in ('missing', 'late6'): return dict(blocked=True, gate_fault='APPROACH_FOOTPRINT_MISSING')
        if fp == 'ok': return dict(blocked=n >= 1, gate_fault=None)
        if fp == 'missing': return dict(blocked=n >= 2, gate_fault=None)
        if fp == 'late6': return dict(measure='moves 5.0..6.0 if n < 2, then the footprint arrives')
    if name == 'R2_ok': return dict(contact=False, gate_fault=None)
    if name in ('R2_miswired', 'R2_cut4p5', 'R2_freeze4p5'):
        return dict(contact=False, moved_max=0.005, gate_fault={'R2_miswired': 'memory_points:MISSING', 'R2_cut4p5': 'memory_points:NO_ARRIVAL', 'R2_freeze4p5': 'memory_points:STAMP_NOT_ADVANCING'}[name]) if cand else dict(contact=True, gate_fault=None)
    if name in ('R2_cut_while_driving', 'R2_freeze_while_driving'):
        return dict(stop_after_event=True, gate_fault='memory_points:NO_ARRIVAL' if 'cut' in name else 'memory_points:STAMP_NOT_ADVANCING') if cand else dict(stop_after_event=False, gate_fault=None)
    if name == 'R2_empty_cloud_normal': return dict(moved_min=0.4, gate_fault=None)
    if name == 'R2_monitor_topic_drift': return dict(measure='A1 cross-check only (heartbeat cannot see it); contact possible' if cand else 'contact expected (fixed: undetected)')
    if name == 'G_normal': return dict(moved_min=0.5, gate_fault=None, epoch_max=0)
    if name == 'G_stall_reset': return dict(epoch_max=1, latched=True, fault_goals=True, resume_after_reset=False) if cand else dict(epoch_max=0, latched=False, fault_goals=False, resume_after_reset=True)
    if name == 'G_sensor_reset': return dict(epoch_max=1, latched=True, fault_goals=True, resume_after_reset=False)
    if name == 'G_sensor_newgoal_reset': return dict(epoch_max=1, latched=True, resume_after_reset=False) if cand else dict(epoch_max=1, latched=True, resume_after_reset=True)
    if name == 'G_restart': return dict(new_boot_id=True, resume_after_restart=False) if cand else dict(new_boot_id=None, resume_after_restart=True)
    return {}


def read_bag(path):
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    tm = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = ['/harness/wt', '/stall_detector/status_json', '/cmd_vel', '/cmd_vel_raw', '/cmd_vel_pre_cm', '/polygon_approach', '/navigate_to_pose/_action/status']
    r.set_filter(rosbag2_py.StorageFilter(topics=[w for w in want if w in tm])); out = {w: [] for w in want}; wt_map = []
    while r.has_next():
        tp, data, t = r.read_next(); m = deserialize_message(data, get_message(tm[tp])); t *= 1e-9
        if tp == '/harness/wt': wt_map.append((t, m.data))
        elif tp == '/stall_detector/status_json': out[tp].append((t, json.loads(m.data)))
        elif tp == '/polygon_approach': out[tp].append((t, len(m.polygon.points)))
        elif tp == '/navigate_to_pose/_action/status': out[tp].append((t, sorted((bytes(g.goal_info.goal_id.uuid).hex()[:8], g.status) for g in m.status_list)))
        else: out[tp].append((t, m.linear.x, m.angular.z))
    wm = np.array(wt_map) if wt_map else np.zeros((0, 2))
    def to_wt(t):
        if not len(wm): return None
        k = int(np.clip(np.searchsorted(wm[:, 0], t), 1, len(wm) - 1)); (t0, w0), (t1, w1) = wm[k - 1], wm[k]
        return float(w0 + (t - t0) * (w1 - w0) / (t1 - t0)) if t1 > t0 else float(w0)
    return {k: [(to_wt(x[0]),) + tuple(x[1:]) for x in v] for k, v in out.items()}


def metrics(r, sc, out_dir, name, variant):
    m = H.M(r, sc); b = read_bag(os.path.join(out_dir, 'bag')); ev = sc.get('_event_t', 0.0)
    st = [(t, j) for t, j in b['/stall_detector/status_json'] if t is not None]
    faults = sorted({x for t, j in st if t >= ev - 0.5 for x in (j.get('fault_reasons') or []) + (j.get('last_fault_reasons') or [])})
    states = sorted({j.get('state') for t, j in st if t >= 0})
    epochs = [j.get('fault_epoch') for t, j in st]
    out = [(t, v, w) for t, v, w in b['/cmd_vel'] if t is not None]
    nz = lambda v, w: abs(v) > 1e-4 or abs(w) > 1e-4
    first_zero_after = next((t for t, v, w in out if t >= ev and not nz(v, w) and all(not nz(v2, w2) for t2, v2, w2 in out if t <= t2 <= t + 0.3)), None)
    robot = m.robot
    moved_after = lambda t0, t1=1e9: m.moved_between(t0, min(t1, robot[-1][0] if robot else 0))
    res = dict(variant=variant, scenario=name, moved_total=m.moved_between(0.0, 99.0), moved_after_event=moved_after(ev), min_gap_m=round(r['mingap'], 4), contact=bool(r['mingap'] <= 0.0),
               gate_states=states, gate_fault_reasons=faults[:12], epoch_max=max([e for e in epochs if e is not None], default=None), epoch_series_changes=[(round(t, 2), j.get('fault_epoch')) for k, (t, j) in enumerate(st) if k == 0 or j.get('fault_epoch') != st[k - 1][1].get('fault_epoch')][:10],
               latched_seen=any(j.get('fault_latched') for t, j in st), fault_goals_seen=max((j.get('fault_goals_blocking') or 0 for t, j in st), default=0),
               boot_ids=sorted({j.get('gate_boot_id') for t, j in st if j.get('gate_boot_id')}), gate_out_zero_after_event_s=None if first_zero_after is None else round(first_zero_after - ev, 3),
               approach_polygon_points=sorted({n for t, n in b['/polygon_approach'] if t is not None and t >= ev}), event_t=ev)
    if '_reset_t' in sc or '_pause_t' in sc:
        t0 = sc.get('_reset_t', sc.get('_restart', (0, 0))[1] if '_restart' in sc else 0)
        res['moved_after_reset_or_restart'] = moved_after(t0); res['moved_after_pause'] = moved_after(sc['_pause_t']) if '_pause_t' in sc else None
        res['state_after_pause'] = sorted({j.get('state') for t, j in st if t >= sc.get('_pause_t', 0)})
    if '_restart' in sc: res['moved_after_restart'] = moved_after(sc['_restart'][1])
    return res


def verdict(res, pred, out_dir, sc):
    hl = os.path.join(out_dir, 'helper.jsonl'); txt = open(hl).read() if os.path.exists(hl) else ''
    if sc.get('_helpers') and '"start"' not in txt: return 'INVALID', 'helper did not start'
    if any('relay:' in h and (':cut:' in h or ':late:' in h or ':freeze:' in h) for h in sc.get('_helpers', [])) and '"relay_switch"' not in txt: return 'INVALID', 'relay switch not logged'
    if sc.get('_mock_nav') and '"goal_executing"' not in txt: return 'INVALID', 'mock goal never executed'
    if '_reset_t' in sc and '"reset_response"' not in txt: return 'INVALID', 'reset not called'
    if '_restart' in sc:                                   # the old Gate must really die (rc 0) and exactly one Gate must publish afterwards
        kills = [json.loads(l) for l in txt.splitlines() if '"gate_killed"' in l]
        if not kills or kills[0].get('rc') != 0 or '"gate_started"' not in txt: return 'INVALID', f'gate restart did not happen (kill rc={kills[0].get("rc") if kills else None})'
        flips = sum(1 for (t, e) in res['epoch_series_changes'] if t >= sc['_restart'][1])
        if flips > 2: return 'INVALID', f'two Gate instances publishing (fault_epoch flips {flips} times after the restart)'
    if 'measure' in pred: return 'MEASURE', pred['measure']
    bad = []
    if 'blocked' in pred:
        blocked = res['moved_after_event'] < 0.01
        if blocked != pred['blocked']: bad.append(f"blocked={blocked}")
    if 'contact' in pred and res['contact'] != pred['contact']: bad.append(f"contact={res['contact']}")
    if 'moved_max' in pred and res['moved_total'] > pred['moved_max']: bad.append(f"moved={res['moved_total']}")
    if 'moved_min' in pred and res['moved_total'] < pred['moved_min']: bad.append(f"moved={res['moved_total']}")
    if 'gate_fault' in pred:
        if pred['gate_fault'] is None and any(not x.startswith('startup') for x in res['gate_fault_reasons']): bad.append(f"unexpected faults {res['gate_fault_reasons'][:3]}")
        if pred['gate_fault'] and not any(pred['gate_fault'] in x for x in res['gate_fault_reasons']): bad.append(f"missing fault {pred['gate_fault']} (got {res['gate_fault_reasons'][:3]})")
    if 'stop_after_event' in pred:
        stopped = res['gate_out_zero_after_event_s'] is not None and res['gate_out_zero_after_event_s'] < 1.0
        if stopped != pred['stop_after_event']: bad.append(f"stopped={stopped}")
    if 'epoch_max' in pred and res['epoch_max'] != pred['epoch_max']: bad.append(f"epoch_max={res['epoch_max']}")
    if 'latched' in pred and res['latched_seen'] != pred['latched']: bad.append(f"latched={res['latched_seen']}")
    if 'fault_goals' in pred and (res['fault_goals_seen'] > 0) != pred['fault_goals']: bad.append(f"fault_goals={res['fault_goals_seen']}")
    if 'resume_after_reset' in pred and (res['moved_after_pause'] > 0.02) != pred['resume_after_reset']: bad.append(f"resumed={res['moved_after_pause']}")
    if 'resume_after_restart' in pred and (res['moved_after_pause'] > 0.02) != pred['resume_after_restart']: bad.append(f"resumed={res['moved_after_pause']}")
    if pred.get('new_boot_id') and len(res['boot_ids']) != 2: bad.append(f"boot_ids={res['boot_ids']}")
    return ('PASS', '') if not bad else ('FAIL', '; '.join(bad))


def sha(p): return hashlib.sha256(open(p, 'rb').read()).hexdigest()


def main():
    variants = a.variants.split(','); names = [n for n in SC if not a.only or any(n.startswith(o) for o in a.only.split(','))]
    root = os.path.join(WS, 'runs', a.run_id); os.makedirs(root, exist_ok=True)
    srcs = [os.path.join(WS, x) for x in ('fixed2/nodes/stall_detector_node.py', 'fixed2/nodes/obstacle_memory_node.py', 'fixed3/nodes/obstacle_memory_node.py', 'fixed2/config/collision_monitor_limo.yaml', 'harness/safety_harness.py', 'tools/r1r2_gate_helper.py', 'tools/r1r2_gate_live_test.py')]
    json.dump(dict(run_id=a.run_id, domain=a.domain, started=time.strftime('%Y-%m-%dT%H:%M:%S%z'), reps=a.reps, variants=variants, scenarios=names, candidate_gate=PROTO, candidate_gate_sha256=sha(PROTO),
                   candidate_params_on=CAND_ON, sources={os.path.relpath(p, WS): sha(p) for p in srcs}, cm_binary=sha(H.CM_BIN), predictions={n: {v: predict(n, v) for v in variants} for n in names}),
              open(os.path.join(root, 'meta.json'), 'w'), indent=1)
    rows = {}
    for rep in range(1, a.reps + 1):
        for name in names:
            for variant in variants:
                sc = SC[name]; out = os.path.join(root, variant, f'{name}_rep{rep}')
                if os.path.exists(out): sys.exit(f'{out} exists, refusing to overwrite')
                os.makedirs(out); helper = None; tasks = list(sc.get('_helpers', []))
                if '_restart' in sc: tasks.append(f"gate_restart:{os.path.join(out, 'gate.params.yaml')}:{pick(variant, 'nodes/stall_detector_node.py')}:{sc['_restart'][0]}:{sc['_restart'][1]}")
                if tasks:
                    cmd = [sys.executable, os.path.join(HERE, 'r1r2_gate_helper.py'), '--log', os.path.join(out, 'helper.jsonl')] + [x for t in tasks for x in ('--task=' + t,)]
                    helper = subprocess.Popen(cmd, stdout=open(os.path.join(out, 'helper.log'), 'w'), stderr=subprocess.STDOUT, start_new_session=True, env=H.node_env())
                try: r = H.run(name, sc, variant, out, bag=True)
                finally:
                    if helper is not None:
                        try: os.killpg(helper.pid, signal.SIGKILL)
                        except Exception: pass
                    pf = os.path.join(out, 'gate_restarted.pid')
                    if os.path.exists(pf):
                        try: os.killpg(int(open(pf).read()), signal.SIGKILL)
                        except Exception: pass
                res = metrics(r, sc, out, name, variant); pred = predict(name, variant); res['prediction'] = pred; res['verdict'], res['why'] = verdict(res, pred, out, sc); res['rep'] = rep
                json.dump(res, open(os.path.join(out, 'metrics.json'), 'w'), indent=1); rows[f'{variant}/{name}_rep{rep}'] = res
                print(f"{res['verdict']:8s} {variant:9s} {name:26s} rep{rep} moved={res['moved_total']} after_ev={res['moved_after_event']} gap={res['min_gap_m']} faults={res['gate_fault_reasons'][:2]} epoch={res['epoch_max']} "
                      f"stop_s={res['gate_out_zero_after_event_s']} {res.get('moved_after_pause', '')} {res['why']}", flush=True)
                json.dump(rows, open(os.path.join(root, 'summary.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
