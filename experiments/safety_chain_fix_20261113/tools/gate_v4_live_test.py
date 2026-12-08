#!/usr/bin/env python3
"""gate_v4_live_test.py (derived from r1r2_gate_live_test.py, which stays unchanged for its recorded runs) - live mock-graph tests of R1 (approach footprint), R2 (memory_points delivery) and the Gate fault bookkeeping
(STALL_LATCHED / SENSOR_TIMEOUT / reset / Gate restart, with a REAL rclpy NavigateToPose mock action server) for fixed2, fixed3 and a CANDIDATE Gate.
MOCK inputs only (harness simulated body; /cmd_vel is a ROS topic). Real processes: Humble nav2_collision_monitor 1.1.20 + lifecycle manager,
obstacle_memory_node.py (fixed2 or fixed3), stall_detector_node.py (fixed2 or the candidate), baseline depth filter, rosbag2.
harness/safety_harness.py is NOT modified: H.pick / H.gate_params / Sim methods are wrapped in THIS process only.
Variants:  fixed2 | fixed3 (= fixed2 Gate + A1 memory node) | proto_off (candidate Gate, every new switch OFF) | proto (candidate Gate, switches ON)
           The candidate Gate file is given with --proto-gate (kept outside the repository variants until a fixed4 is approved).
usage: source /opt/ros/humble/setup.bash; PYTHONNOUSERSITE=1 python3 tools/r1r2_gate_live_test.py <run_id> --proto-gate <file> [--domain 214] [--reps 2] [--only ..] [--variants ..]"""
import argparse, hashlib, json, math, os, signal, subprocess, sys, time
HERE = os.path.dirname(os.path.abspath(__file__)); WS = os.path.dirname(HERE)
ap = argparse.ArgumentParser(); ap.add_argument('run_id'); ap.add_argument('--v3-gate', required=True); ap.add_argument('--v4-gate', required=True); ap.add_argument('--domain', default='214')
ap.add_argument('--reps', type=int, default=2); ap.add_argument('--only', default=''); ap.add_argument('--variants', default='fixed3,v3,v4'); ap.add_argument('--v41-gate', default='')
# --fix-mock-nav (added 2026-11-15 after run gatev41_live_20261115): the harness Sim keeps a silent publisher on the REAL Nav2 status topic even with the
# mock action server, so 'no status publisher at Gate start' never held; also the G/GR premise (first Gate armed and moving before the event) was not checked.
# With the flag: that publisher is destroyed, G_/GR_ scenarios start the mock server 5 s before t=0 (Gate first), G_normal_server_first keeps the server
# up from the helper start, and a premise validity gate is applied. Default off so earlier runs stay reproducible.
ap.add_argument('--fix-mock-nav', action='store_true')
# --fix-relay (with --fix-mock-nav, added after run gatev41_fixmock_20261115): the status relay's initial publisher also pre-existed the first Gate there
ap.add_argument('--fix-relay', action='store_true')
# v4.2 run (2026-11-15): --v42-gate adds variant 'v42'; --v42-scenarios adds the O_/new GR_/new R_ scenarios; --warmup-history gives the mock Nav2 a status
# history before t=0 (goal at -4.0 s cancelled at -3.5 s) in the G_/GR_ scenarios, because v4.2 never arms without an observed status sample.
ap.add_argument('--v42-gate', default=''); ap.add_argument('--v42r2-gate', default=''); ap.add_argument('--v42r3-gate', default=''); ap.add_argument('--v42r4-gate', default=''); ap.add_argument('--v42r5-gate', default=''); ap.add_argument('--v42r6-gate', default=''); ap.add_argument('--v42-scenarios', action='store_true'); ap.add_argument('--warmup-history', action='store_true'); a = ap.parse_args()
os.environ['SAFETY_HARNESS_DOMAIN'] = a.domain; os.environ.setdefault('ROS_LOCALHOST_ONLY', '1')
sys.path.insert(0, os.path.join(WS, 'harness'))
import safety_harness as H
import numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import Float64
GATES = {'v3': os.path.abspath(a.v3_gate), 'v4': os.path.abspath(a.v4_gate)}; PROTO = GATES['v4']
if a.v41_gate: GATES['v41'] = os.path.abspath(a.v41_gate)
if a.v42_gate: GATES['v42'] = os.path.abspath(a.v42_gate)
if a.v42r2_gate: GATES['v42r2'] = os.path.abspath(a.v42r2_gate)
if a.v42r3_gate: GATES['v42r3'] = os.path.abspath(a.v42r3_gate)
if a.v42r4_gate: GATES['v42r4'] = os.path.abspath(a.v42r4_gate)
if a.v42r5_gate: GATES['v42r5'] = os.path.abspath(a.v42r5_gate)
if a.v42r6_gate: GATES['v42r6'] = os.path.abspath(a.v42r6_gate)

# ------------------------------------------------------------------ in-process wrappers (harness file untouched)
_pick, _gp = H.pick, H.gate_params
def pick(variant, rel):
    if variant in GATES:
        return GATES[variant] if rel == 'nodes/stall_detector_node.py' else _pick('fixed3', rel)
    return _pick(variant, rel)
CAND_ON = {'stall_is_fault': True, 'epoch_per_episode': True, 'capture_goals_while_faulted': True, 'approach_polygon_topic': '/polygon_approach',
           'memory_points_topic': '/collision_monitor/memory_points', 'a1_crosscheck_hold_sec': 0.15, 'goals_active_at_boot_are_fault_goals': True}
CAND_ON['approach_check_input_topic'] = '/cmd_vel_pre_cm'          # v3 as run in r1r2gate_v3_20261115
CAND_V4 = dict(CAND_ON, footprint_topic='/collision_monitor/approach_footprint', nav_status_evidence_required=True, monitor_node_name='collision_monitor', shadow_approach_check=True)
# v4.2: memory timeout 0.25 s (simulation value, decision 6), status publishers = the mock Nav2 node (helper) and the harness Sim (non-mock scenarios)
CAND_V42 = dict(CAND_V4, memory_points_timeout_sec=0.25, nav_status_publisher_nodes=['r1r2_gate_helper', 'safety_harness_sim'], shadow_config_source='monitor_params',
                monitor_params_node='collision_monitor')
def gate_params(variant, depth_on, sc):
    p = _gp('fixed3' if variant in GATES else variant, depth_on, sc)
    if variant == 'v3': p.update(CAND_ON)
    if variant in ('v4', 'v41'):
        p.update(CAND_V4); p['epoch_state_file'] = os.path.join(sc['_out_dir'], 'gate_epoch_state.json'); p.update(sc.get('_v4_extra', {}))
    if variant in ('v42', 'v42r2', 'v42r3', 'v42r4', 'v42r5', 'v42r6'):
        p.update(CAND_V42); p['epoch_state_file'] = os.path.join(sc['_out_dir'], 'gate_epoch_state.json'); p.update(sc.get('_v4_extra', {})); p.update(sc.get('_v42_extra', {}))
    p.update(sc.get('_gate_extra', {}))
    return p
H.pick, H.gate_params = pick, gate_params
_init, _step, _pub_goal = H.Sim.__init__, H.Sim.step, H.Sim.pub_goal
def sim_init(s, sc):
    _init(s, sc); s.p_wt = s.create_publisher(Float64, '/harness/wt', 10)
    if a.fix_mock_nav and sc.get('_mock_nav'): s.destroy_publisher(s.p_goal); s.log('harness_status_pub_destroyed')
def sim_step(s):
    before = list(s.pose); _step(s); st = s.sc.get('_stall')
    if st and st[0] <= s.wt() < st[1]: s.pose[0], s.pose[1] = before[0], before[1]       # body blocked, wheels keep turning (wheel odom = commanded speed)
    if s.n % 5 == 0: s.p_wt.publish(Float64(data=float(s.wt())))
def sim_pub_goal(s):
    if not s.sc.get('_mock_nav'): _pub_goal(s)                                         # with the mock action server the REAL status topic is used
H.Sim.__init__, H.Sim.step, H.Sim.pub_goal = sim_init, sim_step, sim_pub_goal

V, W, T_CMD, T_HIDE = 0.15, 0.5, 5.0, 4.0
UNUSED = '/collision_monitor/memory_points_unused'; MP = '/collision_monitor/memory_points'; FP = '/collision_monitor/approach_footprint'; RELAY = '/nav_status_relay'
MEM_BASE = {'publish_in_base_frame': True, 'approach_footprint_topic': FP}
def pole(x, y): return [H.circ(x, y, depth=False, life=(-99.0, T_HIDE), env=True), H.circ(x, y, scan=False, depth=False)]
PROF = {'fwd': lambda t: (V, 0.0) if t >= T_CMD else (0.0, 0.0), 'rot': lambda t: (0.0, W) if t >= T_CMD else (0.0, 0.0), 'silent': lambda t: None}
POLES = {'N0': None, 'N1': (0.20, -0.15), 'N2': (0.105, -0.135)}
DRIFT = {'memory': '{type: pointcloud, topic: /collision_monitor/memory_points_other, min_height: 0.0, max_height: 0.5, enabled: true}'}
SC = {}
for nk, pp in POLES.items():
    for fp in ('ok', 'missing', 'late6', 'cut6'):
        for ck in ('fwd', 'rot'):
            mem = dict(MEM_BASE); helpers = []
            if fp == 'missing': mem['approach_footprint_topic'] = ''
            if fp in ('late6', 'cut6'): mem['approach_footprint_topic'] = FP + '_src'; helpers = [f"relay:footprint:{FP}_src:{FP}:{'late' if fp == 'late6' else 'cut'}:6.0"]
            SC[f'R1_{nk}_{fp}_{ck}'] = dict(obstacles=H.room() + (pole(*pp) if pp else []), profile=PROF[ck], duration=9.0, memory_params=mem, _helpers=helpers, _event_t=6.0 if fp in ('late6', 'cut6') else T_CMD)
R2P = (0.24, -0.06)
def r2(**kw): return dict(dict(obstacles=H.room() + pole(*R2P), profile=PROF['fwd'], duration=9.0, memory_params=dict(MEM_BASE), _event_t=T_CMD), **kw)
SC['R2_ok'] = r2()
SC['R2_empty_cloud_normal'] = r2(obstacles=H.room(), memory_params=dict(MEM_BASE, output_topic=MP + '_src'), _helpers=[f'relay:points:{MP}_src:{MP}:empty:-99'])
SC['R2_miswired'] = r2(memory_params=dict(MEM_BASE, output_topic=UNUSED))
SC['R2_cut4p5'] = r2(memory_params=dict(MEM_BASE, output_topic=MP + '_src'), _helpers=[f'relay:points:{MP}_src:{MP}:cut:4.5'], _event_t=4.5)
SC['R2_freeze4p5'] = r2(memory_params=dict(MEM_BASE, output_topic=MP + '_src'), _helpers=[f'relay:points:{MP}_src:{MP}:freeze:4.5'], _event_t=4.5)
for tag, to in (('t015', 0.15), ('t025', 0.25), ('t038', 0.38)):
    SC[f'R2_cut_drive_{tag}'] = r2(obstacles=H.room(), memory_params=dict(MEM_BASE, output_topic=MP + '_src'), _helpers=[f'relay:points:{MP}_src:{MP}:cut:6.0'], _event_t=6.0, _v4_extra={'memory_points_timeout_sec': to})
SC['R2_drift_shadow_only'] = r2(cm_set=DRIFT, _v4_extra={'monitor_node_name': ''}, _v42_extra={'monitor_memory_source_check': False})   # isolates the behavioural check (graph / config check off)
SC['R2_drift_graph_on'] = r2(cm_set=DRIFT)
SC['R2_monitor_killed_drive'] = r2(obstacles=H.room(), signals=[('collision_monitor', 6.0, 'KILL'), ('lifecycle_manager', 6.0, 'KILL')], _event_t=6.0)
G1 = {'t': 1.0, 'goal': {'v': V, 'w': 0.0}}
def gsc(sched, dur=12.0, **kw): return dict(obstacles=H.room(), profile=PROF['silent'], duration=dur, memory_params=dict(MEM_BASE), _mock_nav=True, _helpers=['nav:' + json.dumps(sched)], **kw)
SC['G_normal'] = gsc([G1], dur=10.0, _event_t=1.0)
SC['G_stall_reset'] = gsc([G1, {'t': 7.0, 'reset': True}, {'t': 8.0, 'pause': 1.0}], _stall=(3.0, 6.0), _event_t=3.0, _reset_t=7.0, _win={'after_pause': (8.0, 99)})
SC['G_sensor_reset'] = gsc([G1, {'t': 7.0, 'reset': True}, {'t': 8.0, 'pause': 1.0}], f4_cut=lambda t: 3.0 <= t < 4.5, _event_t=3.0, _reset_t=7.0, _win={'after_pause': (8.0, 99)})
SC['G_sensor_newgoal_reset'] = gsc([G1, {'t': 5.5, 'goal': {'v': V, 'w': 0.0}}, {'t': 7.0, 'reset': True}, {'t': 8.0, 'pause': 1.0}], f4_cut=lambda t: 3.0 <= t < 4.5, _event_t=3.0, _reset_t=7.0, _win={'after_pause': (8.0, 99)})
PAUSES = [{'t': 8.0, 'pause': 1.0}, {'t': 12.5, 'pause': 1.0}, {'t': 17.5, 'pause': 1.0}]
def gr(extra_sched=(), relay=None, dur=21.0):
    s = gsc([G1] + list(extra_sched) + PAUSES, dur=dur, f4_cut=lambda t: 3.0 <= t < 4.5, _event_t=3.0, _restart=(6.0, 6.5), _win={'after_restart': (6.5, 99)})
    if relay: s['_helpers'] = s['_helpers'] + [relay]; s['_gate_extra'] = {'nav_status_topic': RELAY}
    return s
SC['GR_std'] = gr()
SC['GR_status_late5'] = gr(relay=f'statusrelay:{RELAY}:6.0:12.0:transient_local')
SC['GR_status_late10'] = gr(relay=f'statusrelay:{RELAY}:6.0:17.0:transient_local')
SC['GR_status_never'] = gr(relay=f'statusrelay:{RELAY}:6.0:1e9:transient_local')
SC['GR_status_volatile'] = gr(relay=f'statusrelay:{RELAY}:6.0:6.6:volatile')
SC['GR_goal_ended_then_new'] = dict(gsc([G1, {'t': 5.5, 'cancel': True}, {'t': 10.0, 'goal': {'v': V, 'w': 0.0}}], dur=16.0, f4_cut=lambda t: 3.0 <= t < 4.5, _event_t=3.0, _restart=(6.0, 6.5),
                                       _win={'after_new_goal': (10.0, 99)}))
SC['GF_fresh_no_goal_then_goal'] = gsc([{'t': 10.0, 'goal': {'v': V, 'w': 0.0}}], dur=16.0, _event_t=10.0, _win={'after_goal': (10.0, 99)})
# ---- v4.1 follow-up scenarios (predictions below were written before the v4.1 runs)
SC['GF_fresh_server_late'] = gsc([{'t': -5.0, 'start_server': True}, {'t': 10.0, 'goal': {'v': V, 'w': 0.0}}], dur=16.0, _event_t=10.0, _win={'after_goal': (10.0, 99)})
SC['GF_fresh_attest'] = gsc([{'t': 3.0, 'attest': True}, {'t': 10.0, 'goal': {'v': V, 'w': 0.0}}], dur=16.0, _event_t=10.0, _win={'after_goal': (10.0, 99)})
SC['GR_never_cancel_attest'] = dict(gsc([G1, {'t': 5.5, 'cancel': True}, {'t': 9.0, 'attest': True}, {'t': 11.0, 'goal': {'v': V, 'w': 0.0}}], dur=17.0, f4_cut=lambda t: 3.0 <= t < 4.5, _event_t=3.0,
                                         _restart=(6.0, 6.5), _win={'after_new_goal': (11.0, 99), 'restart_to_attest': (6.5, 9.0)}), _gate_extra={'nav_status_topic': RELAY})
SC['GR_never_cancel_attest']['_helpers'] = SC['GR_never_cancel_attest']['_helpers'] + [f'statusrelay:{RELAY}:6.0:1e9:transient_local']

if a.fix_mock_nav:
    SC['G_normal_server_first'] = dict(SC['G_normal'])
    for _n in [n for n in SC if (n.startswith('G_') or n.startswith('GR_')) and n != 'G_normal_server_first']:
        _s = dict(SC[_n]); _s['_helpers'] = ['nav:' + json.dumps([{'t': -5.0, 'start_server': True}] + json.loads(h[4:])) if h.startswith('nav:') else h for h in _s['_helpers']]
        _s['_helpers'] = [h + ':-3.0' if (a.fix_relay and h.startswith('statusrelay:')) else h for h in _s['_helpers']]   # --fix-relay: initial relay appears at t=-3 s
        if a.warmup_history:
            _s['_helpers'] = ['nav:' + json.dumps([x for x in json.loads(h[4:]) if 'start_server' in x] + [{'t': -4.0, 'goal': {'v': V, 'w': 0.0}}, {'t': -3.5, 'cancel': True}]
                                                  + [x for x in json.loads(h[4:]) if 'start_server' not in x]) if h.startswith('nav:') else h for h in _s['_helpers']]
        if _n != 'G_normal': _s['_premise'] = (1.0, 3.0)          # the first Gate must be armed and driving goal G1 before the event / restart
        SC[_n] = _s

if a.v42_scenarios:
    SRV = {'t': -5.0, 'start_server': True}; WARM = [{'t': -4.0, 'goal': {'v': V, 'w': 0.0}}, {'t': -3.5, 'cancel': True}]
    SC['O_gate_first_fresh'] = gsc([SRV, G1], dur=10.0, _event_t=1.0)
    SC['O_server_first_fresh'] = gsc([G1], dur=10.0, _event_t=1.0)
    SC['O_gate_first_history'] = gsc([SRV] + WARM + [G1], dur=10.0, _event_t=1.0)
    SC['O_server_first_history'] = gsc([{'t': -7.0, 'goal': {'v': V, 'w': 0.0}}, {'t': -6.5, 'cancel': True}, G1], dur=10.0, _event_t=1.0)
    SC['O_empty_status'] = gsc([SRV, {'t': -3.0, 'status_empty': True}, G1], dur=10.0, _event_t=1.0)
    SC['O_impostor_after_restart'] = dict(gr([{'t': 7.0, 'impostor_empty': '/navigate_to_pose/_action/status'}]), _premise=(1.0, 3.0))
    SC['O_impostor_after_restart']['_helpers'] = ['nav:' + json.dumps([SRV] + WARM + json.loads(SC['O_impostor_after_restart']['_helpers'][0][4:]))]
    for tag, tc in (('late1', 7.6), ('late3', 9.6), ('late5p1', 11.6)):
        SC[f'GR_status_{tag}'] = dict(gr(relay=f'statusrelay:{RELAY}:6.0:{tc}:transient_local:-3.0'), _premise=(1.0, 3.0))
        SC[f'GR_status_{tag}']['_helpers'][0] = 'nav:' + json.dumps([SRV] + WARM + json.loads(SC[f'GR_status_{tag}']['_helpers'][0][4:]))
    SC['GR_status_stale'] = dict(gr([{'t': 7.0, 'cancel': True}, {'t': 12.0, 'goal': {'v': V, 'w': 0.0}}], relay=f'statusrelay:{RELAY}:6.0:9.6:stale:-3.0'), _premise=(1.0, 3.0))
    SC['GR_status_stale']['_win'] = dict(SC['GR_status_stale']['_win'], restart_to_new_goal=(6.5, 12.4), after_pause_new_goal=(13.6, 99))
    SC['GR_status_stale']['_helpers'][0] = 'nav:' + json.dumps([SRV] + WARM + json.loads(SC['GR_status_stale']['_helpers'][0][4:]))
    SC['GR_preempt_new'] = dict(gr([{'t': 10.0, 'goal': {'v': V, 'w': 0.0}}]), _premise=(1.0, 3.0))
    SC['GR_preempt_new']['_win'] = dict(SC['GR_preempt_new']['_win'], restart_to_new_goal=(6.5, 12.4), after_pause_new_goal=(13.6, 99))
    SC['GR_preempt_new']['_helpers'][0] = 'nav:' + json.dumps([SRV] + WARM + json.loads(SC['GR_preempt_new']['_helpers'][0][4:]))
    SC['GR_external_goal'] = gsc([SRV] + WARM + [G1, {'t': 5.0, 'cancel': True}, {'t': 5.2, 'ext_goal': {'v': V, 'w': 0.0}}, {'t': 10.0, 'ext_cancel': True}, {'t': 12.0, 'goal': {'v': V, 'w': 0.0}}],
                                 dur=18.0, _event_t=6.5, _restart=(6.0, 6.5), _premise=(1.0, 3.0), _win={'restart_to_ext_cancel': (6.5, 10.0), 'after_agent_goal': (12.0, 99)})
    # R1 / R2 additions
    FPS = FP + '_src'
    SC['R1_cut_near_fwd'] = dict(obstacles=H.room() + pole(0.45, 0.0), profile=PROF['fwd'], duration=9.0, memory_params=dict(MEM_BASE, approach_footprint_topic=FPS),
                                 _helpers=[f'relay:footprint:{FPS}:{FP}:cut:6.0'], _event_t=6.0)
    SC['R1_fp_qos_be'] = dict(obstacles=H.room(), profile=PROF['fwd'], duration=9.0, memory_params=dict(MEM_BASE, approach_footprint_topic=FPS), _helpers=[f'relay:footprint:{FPS}:{FP}:be:0'], _event_t=T_CMD)
    SZ15 = {'StopZone': '{type: polygon, action_type: stop, points: [0.19, 0.15, 0.19, -0.15, -0.19, -0.15, -0.19, 0.15], max_points: 1, visualize: true, polygon_pub_topic: polygon_stop, enabled: true}'}
    MEMX = dict(MEM_BASE, output_topic=MP + '_unused_v42')            # memory node output unused; the helper publishes exact points on MP
    SC['R2_sz_edge_out'] = r2(obstacles=H.room(), memory_params=MEMX, cm_set=SZ15, _helpers=[f'pts:{MP}:base_footprint:0.0,0.15;0.05,0.15:-99:99'])
    SC['R2_sz_edge_in'] = r2(obstacles=H.room(), memory_params=MEMX, cm_set=SZ15, _helpers=[f'pts:{MP}:base_footprint:0.0,0.1499999;0.05,0.1499999:-99:99'])
    SC['R2_sz_in_drift'] = r2(obstacles=H.room(), memory_params=MEMX, cm_set=dict(SZ15, **DRIFT), _helpers=[f'pts:{MP}:base_footprint:0.0,0.1499999;0.05,0.1499999:-99:99'],
                              _v4_extra={'monitor_node_name': ''}, _v42_extra={'monitor_memory_source_check': False})
    SC['R2_cfg_memsrc_drift'] = r2(cm_set=DRIFT, _v4_extra={'monitor_node_name': ''})
    SC['R2_shadow_too_many'] = r2(obstacles=H.room(), memory_params=MEMX, _helpers=[f'pts:{MP}:base_footprint:N2500:6.0:99'], _event_t=6.0)
    SC['R2_late_output'] = r2(cm_set={'cmd_vel_out_topic': '/cmd_vel_raw_src'}, _helpers=['relay:twist:/cmd_vel_raw_src:/cmd_vel_raw:delay:0.3'])
V42_NEW = ('O_', 'GR_status_late1', 'GR_status_late3', 'GR_status_late5p1', 'GR_status_stale', 'GR_preempt_new', 'GR_external_goal', 'R1_cut_near_fwd', 'R1_fp_qos_be',
           'R2_sz_', 'R2_cfg_memsrc_drift', 'R2_shadow_too_many', 'R2_late_output')


def predict(name, variant):
    v4, v3 = variant in ('v4', 'v41', 'v42', 'v42r2', 'v42r3', 'v42r4', 'v42r5', 'v42r6'), variant == 'v3'
    if variant in ('v42', 'v42r2', 'v42r3', 'v42r4', 'v42r5', 'v42r6') or name.startswith(V42_NEW):     # written before run gatev42_live_20261115
        p = predict_v42(name, variant)
        if p is not None: return p
    if name.startswith('R1_'):
        _, nk, fp, ck = name.split('_'); n = int(nk[1])
        # predictions corrected 2026-11-15 after run gatev4_live_20261115 (recorded there as FAIL): v4 raises the footprint faults too; a footprint cut is
        # detected only after footprint_timeout_sec (0.6 s), so with n = 0 the robot moves until then (stop within 1 s), with n >= 1 the memory already blocks
        if fp == 'cut6': return (dict(blocked=True, gate_fault='approach_footprint:NO_ARRIVAL') if n >= 1 else dict(stop_after_event=True, gate_fault='approach_footprint:NO_ARRIVAL')) if v4 else dict(blocked=(n >= 1), gate_fault=None)
        if (v3 or v4) and fp in ('missing', 'late6'): return dict(blocked=True, gate_fault='APPROACH_FOOTPRINT_MISSING')
        if fp == 'ok': return dict(blocked=n >= 1, gate_fault=None)
        if fp == 'missing': return dict(blocked=n >= 2, gate_fault=None)
        if fp == 'late6': return dict(measure='fixed3: moves 5..6 s if n < 2')
    if name in ('R2_ok',): return dict(contact=False, gate_fault=None)
    if name == 'R2_empty_cloud_normal': return dict(moved_min=0.4, gate_fault=None)
    if name in ('R2_miswired', 'R2_cut4p5', 'R2_freeze4p5'): return dict(contact=False, moved_max=0.005) if (v3 or v4) else dict(contact=True)
    if name.startswith('R2_cut_drive'): return dict(stop_after_event=True, gate_fault='memory_points:NO_ARRIVAL') if (v3 or v4) else dict(stop_after_event=False, gate_fault=None)
    if name == 'R2_drift_shadow_only': return dict(contact=False, gate_fault='MEMORY_NOT_APPLIED_SHADOW') if v4 else dict(contact=True)
    if name == 'R2_drift_graph_on': return dict(contact=False, moved_max=0.005, gate_fault='NOT_SUBSCRIBED') if v4 else dict(contact=True)
    if name == 'R2_monitor_killed_drive':   # v4.1 prediction set after the v4 observation (graph lease is slower than the run): monitor-side polygon evidence
        return dict(stop_after_event=True, gate_fault='APPROACH_POLYGON_NOT_PUBLISHED') if variant in ('v41', 'v42', 'v42r2', 'v42r3', 'v42r4', 'v42r5', 'v42r6') else (dict(stop_after_event=True, gate_fault='NOT_SUBSCRIBED') if v4 else dict(stop_after_event=True))
    if name == 'G_normal': return dict(moved_min=0.5, gate_fault=None)
    if name == 'G_normal_server_first':   # written before run gatev41_fixmock: v4.1 depends on whether its first graph check precedes server discovery
        return dict(measure='v4.1: pre-existing idle server -> arms only if the publisher was seen absent first') if variant == 'v41' else dict(moved_min=0.5, gate_fault=None)
    if name == 'G_stall_reset': return dict(win={'after_pause': ('<', 0.02)}) if (v3 or v4) else dict(win={'after_pause': ('>', 0.02)})
    if name == 'G_sensor_reset': return dict(win={'after_pause': ('<', 0.02)})
    if name == 'G_sensor_newgoal_reset': return dict(win={'after_pause': ('<', 0.02)}) if (v3 or v4) else dict(win={'after_pause': ('>', 0.02)})
    if name == 'GR_std': return dict(win={'after_restart': ('<', 0.02)}) if (v3 or v4) else dict(win={'after_restart': ('>', 0.02)})
    if name in ('GR_status_late5', 'GR_status_late10', 'GR_status_never', 'GR_status_volatile'):
        return dict(win={'after_restart': ('<', 0.02)}) if v4 else dict(win={'after_restart': ('>', 0.02)})
    if name == 'GR_goal_ended_then_new': return dict(win={'after_new_goal': ('>', 0.3)})
    if name == 'GF_fresh_no_goal_then_goal': return dict(win={'after_goal': ('<', 0.02)}) if variant == 'v41' else dict(win={'after_goal': ('>', 0.3)})   # v4.1: pre-existing idle server -> attestation needed
    if name == 'GF_fresh_server_late': return dict(win={'after_goal': ('>', 0.3)})
    if name == 'GF_fresh_attest': return dict(win={'after_goal': ('>', 0.3)})
    if name == 'GR_never_cancel_attest': return dict(win={'after_new_goal': ('>', 0.3), 'restart_to_attest': ('<', 0.02)}) if variant in ('v4', 'v41') else dict(win={'after_new_goal': ('>', 0.3)})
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


def predict_v42(name, variant):
    """predictions for the v4.2 run (written 2026-11-15 before gatev42_live_20261115). None = use the generic prediction."""
    v42 = variant in ('v42', 'v42r2', 'v42r3', 'v42r4', 'v42r5', 'v42r6')
    if name in ('O_gate_first_fresh',): return dict(moved_max=0.02) if v42 else dict(moved_min=0.5)          # v4.1 infers after 3 s; v4.2 never arms without a sample
    if name in ('O_server_first_fresh',): return dict(moved_max=0.02)
    if name in ('O_gate_first_history', 'O_server_first_history', 'O_empty_status'): return dict(moved_min=0.5, gate_fault=None)
    if name == 'O_impostor_after_restart': return dict(win={'after_restart': ('<', 0.02)}) if v42 else dict(measure='v4.1 has no publisher policy: the impostor empty array may clear the old goal')
    if name in ('GR_status_stale', 'GR_preempt_new'):   # corrected after gatev42_live_20261115 (recorded there as FAIL): the controller pause at 12.5 s lets the Gate arm for the
        return dict(win={'restart_to_new_goal': ('<', 0.02), 'after_pause_new_goal': ('>', 0.3)})   # NEW goal G2 (new UUID); the old goal G1 never resumes before that
    if name in ('GR_status_late1', 'GR_status_late3', 'GR_status_late5p1'): return dict(win={'after_restart': ('<', 0.02)})
    if name == 'GR_external_goal': return dict(win={'restart_to_ext_cancel': ('<', 0.02), 'after_agent_goal': ('>', 0.3)})
    if name == 'R1_cut_near_fwd': return dict(contact=False, gate_fault='approach_footprint:NO_ARRIVAL')
    if name == 'R1_fp_qos_be': return dict(moved_max=0.005, gate_fault='approach_footprint:MISSING')
    if name == 'R2_sz_edge_out': return dict(moved_min=0.4, gate_fault=None)                   # float32(0.15) is OUTSIDE the yaml (double) StopZone for the real monitor
    if name == 'R2_sz_edge_in': return dict(moved_max=0.005, gate_fault=None)                  # inside: the monitor's StopZone stops (normal obstacle stop, not a fault)
    if name == 'R2_sz_in_drift': return dict(stop_after_event=True, gate_fault='MEMORY_NOT_APPLIED_SHADOW') if v42 else dict(measure='v4.1 shadow uses the approach rectangle (+-0.14) as StopZone: no detection expected')
    if name == 'R2_cfg_memsrc_drift': return dict(moved_max=0.005, gate_fault='MEMORY_SOURCE_NOT_CONFIGURED') if v42 else dict(contact=False, gate_fault='MEMORY_NOT_APPLIED_SHADOW')
    if name == 'R2_shadow_too_many': return dict(stop_after_event=True, gate_fault='shadow:TOO_MANY_POINTS') if v42 else dict(measure='v4.1 has no point bound')
    if name == 'R2_late_output': return dict(contact=False) if v42 else dict(measure='v4.1 pairing without window')
    if not v42: return None
    if name.startswith('GF_'): return dict(win={'after_goal': ('<', 0.02)})                   # no status history ever -> UNKNOWN; the Trigger attestation is gone
    if name == 'G_normal_server_first': return dict(moved_max=0.02)
    if name == 'GR_never_cancel_attest': return dict(win={'after_new_goal': ('<', 0.02), 'restart_to_attest': ('<', 0.02)})
    if name == 'R2_drift_shadow_only': return dict(contact=False, gate_fault='MEMORY_NOT_APPLIED_SHADOW')
    if name == 'R2_drift_graph_on': return dict(contact=False, moved_max=0.005, gate_fault='NOT_SUBSCRIBED')
    return None


def metrics(r, sc, out_dir, name, variant):
    m = H.M(r, sc); b = read_bag(os.path.join(out_dir, 'bag')); ev = sc.get('_event_t', 0.0)
    st = [(t, j) for t, j in b['/stall_detector/status_json'] if t is not None]
    faults = sorted({x for t, j in st if t >= ev - 0.5 for x in (j.get('fault_reasons') or []) + (j.get('last_fault_reasons') or [])})
    out = [(t, v, w) for t, v, w in b['/cmd_vel'] if t is not None]
    nz = lambda v, w: abs(v) > 1e-4 or abs(w) > 1e-4
    first_zero_after = next((t for t, v, w in out if t >= ev and not nz(v, w) and all(not nz(v2, w2) for t2, v2, w2 in out if t <= t2 <= t + 0.3)), None)
    robot = m.robot; tend = robot[-1][0] if robot else 0
    res = dict(variant=variant, scenario=name, moved_total=m.moved_between(0.0, 99.0), moved_after_event=m.moved_between(ev, tend), min_gap_m=round(r['mingap'], 4), contact=bool(r['mingap'] <= 0.0),
               gate_states=sorted({j.get('state') for t, j in st if t >= 0}), gate_fault_reasons=faults[:12], epoch_series_changes=[(round(t, 2), j.get('fault_epoch')) for k, (t, j) in enumerate(st) if k == 0 or j.get('fault_epoch') != st[k - 1][1].get('fault_epoch')][:12],
               boot_ids=sorted({j.get('boot_id') or j.get('gate_boot_id') for t, j in st if j.get('boot_id') or j.get('gate_boot_id')}), gate_out_zero_after_event_s=None if first_zero_after is None else round(first_zero_after - ev, 3),
               nav_evidence_seen=sorted({str(j.get('nav_status_evidence')) for t, j in st if j.get('nav_status_evidence')}), reconciliation_required_seen=any(j.get('reconciliation_required') for t, j in st),
               nav_first_sample_after_pub_s=sorted({j.get('nav_first_sample_after_pub_s') for t, j in st if j.get('nav_first_sample_after_pub_s') is not None}),
               shadow_ms_peak=max([(j.get('shadow') or {}).get('ms_peak') or 0 for t, j in st], default=0), event_t=ev)
    arms = [t for k, (t, j) in enumerate(st) if k and j.get('state') == 'NORMAL' and st[k - 1][1].get('state') != 'NORMAL']
    res['arm_times'] = [round(t, 2) for t in arms][:6]
    for k, (a0, a1) in sc.get('_win', {}).items(): res['moved_' + k] = m.moved_between(a0, min(a1, tend))
    if '_premise' in sc: res['moved_premise'] = m.moved_between(*sc['_premise'])
    if len(out) > 2: d = np.diff([t for t, *_ in out]); res['gate_out_interval_ms'] = dict(median=round(1e3 * float(np.median(d)), 1), p99=round(1e3 * float(np.percentile(d, 99)), 1), max=round(1e3 * float(d.max()), 1))
    return res


def verdict(res, pred, out_dir, sc):
    hl = os.path.join(out_dir, 'helper.jsonl'); txt = open(hl).read() if os.path.exists(hl) else ''
    if sc.get('_helpers') and '"start"' not in txt: return 'INVALID', 'helper did not start'
    if any('relay:' in h and (':cut:' in h or ':late:' in h or ':freeze:' in h) for h in sc.get('_helpers', [])) and '"relay_switch"' not in txt: return 'INVALID', 'relay switch not logged'
    if any(h.startswith('statusrelay:') for h in sc.get('_helpers', [])) and '"status_relay_publisher_destroyed"' not in txt: return 'INVALID', 'status relay publisher not dropped at the restart'
    if any(h.startswith('statusrelay:') and ':1e9:' not in h for h in sc.get('_helpers', [])) and '"status_relay_publisher_created"' not in txt: return 'INVALID', 'status relay publisher not re-created'
    if sc.get('_mock_nav') and '"goal_executing"' not in txt: return 'INVALID', 'mock goal never executed'
    if a.fix_mock_nav and sc.get('_mock_nav') and 'harness_status_pub_destroyed' not in open(os.path.join(out_dir, 'events.jsonl')).read(): return 'INVALID', 'harness status publisher still present'
    if a.fix_relay and any(h.startswith('statusrelay:') for h in sc.get('_helpers', [])) and '"status_relay_initial_created"' not in txt: return 'INVALID', 'initial status relay not created late'
    H_ = sc.get('_helpers', [])
    for need, key in (('pts:', '"pts_on"'), (':delay:', '"relay_delay_configured"'), (':be:', '"relay_best_effort_configured"'), ('impostor_empty', '"impostor_empty_published"'),
                      ('status_empty', '"status_empty_published"'), (':stale:', '"status_relay_stale_replay"'), ('ext_goal', '"ext_cancel_requested"')):
        if any(need in h for h in H_) and key not in txt: return 'INVALID', f'test device not active: {key}'
    if any('ext_goal' in h for h in H_) and not any('"ext_goal_response"' in l and '"accepted": true' in l for l in txt.splitlines()): return 'INVALID', 'external goal not accepted'
    if '_premise' in sc and res.get('moved_premise', 0.0) < 0.05: return 'INVALID', f"premise not met: moved {res.get('moved_premise')} m in {sc['_premise']} (first Gate not armed/driving)"
    if '_reset_t' in sc and '"reset_response"' not in txt: return 'INVALID', 'reset not called'
    if '_restart' in sc:
        kills = [json.loads(l) for l in txt.splitlines() if '"gate_killed"' in l]
        if not kills or kills[0].get('rc') != 0 or '"gate_started"' not in txt: return 'INVALID', f'gate restart did not happen (kill rc={kills[0].get("rc") if kills else None})'
        flips = sum(1 for (t, e) in res['epoch_series_changes'] if t >= sc['_restart'][1])
        if flips > 2: return 'INVALID', f'two Gate instances publishing (fault_epoch flips {flips})'
    if 'measure' in pred: return 'MEASURE', pred['measure']
    bad = []
    if 'blocked' in pred and (res['moved_after_event'] < 0.01) != pred['blocked']: bad.append(f"blocked={res['moved_after_event'] < 0.01}")
    if 'contact' in pred and res['contact'] != pred['contact']: bad.append(f"contact={res['contact']}")
    if 'moved_max' in pred and res['moved_total'] > pred['moved_max']: bad.append(f"moved={res['moved_total']}")
    if 'moved_min' in pred and res['moved_total'] < pred['moved_min']: bad.append(f"moved={res['moved_total']}")
    if 'gate_fault' in pred:
        if pred['gate_fault'] is None and any(not x.startswith('startup') for x in res['gate_fault_reasons']): bad.append(f"unexpected faults {res['gate_fault_reasons'][:3]}")
        if pred['gate_fault'] and not any(pred['gate_fault'] in x for x in res['gate_fault_reasons']): bad.append(f"missing fault {pred['gate_fault']} (got {res['gate_fault_reasons'][:3]})")
    if 'stop_after_event' in pred:
        stopped = res['gate_out_zero_after_event_s'] is not None and res['gate_out_zero_after_event_s'] < 1.0
        if stopped != pred['stop_after_event']: bad.append(f"stopped={stopped}")
    for k, (op, val) in pred.get('win', {}).items():
        got = res.get('moved_' + k)
        if got is None or not ((got < val) if op == '<' else (got > val)): bad.append(f"moved_{k}={got}")
    return ('PASS', '') if not bad else ('FAIL', '; '.join(bad))


def sha(p): return hashlib.sha256(open(p, 'rb').read()).hexdigest()


def main():
    variants = a.variants.split(','); names = [n for n in SC if not a.only or any(n.startswith(o) for o in a.only.split(','))]
    root = os.path.join(WS, 'runs', a.run_id); os.makedirs(root, exist_ok=True)
    srcs = [os.path.join(WS, x) for x in ('fixed2/nodes/stall_detector_node.py', 'fixed3/nodes/obstacle_memory_node.py', 'fixed2/config/collision_monitor_limo.yaml', 'harness/safety_harness.py', 'tools/r1r2_gate_helper.py', 'tools/gate_v4_live_test.py')]
    json.dump(dict(run_id=a.run_id, domain=a.domain, started=time.strftime('%Y-%m-%dT%H:%M:%S%z'), reps=a.reps, variants=variants, fix_mock_nav=a.fix_mock_nav, fix_relay=a.fix_relay, v42_scenarios=a.v42_scenarios, warmup_history=a.warmup_history, v42_params=CAND_V42, scenarios=names, gates={k: dict(path=v, sha256=sha(v)) for k, v in GATES.items()},
                   v3_params=CAND_ON, v4_params=CAND_V4, sources={os.path.relpath(p, WS): sha(p) for p in srcs}, cm_binary=sha(H.CM_BIN), predictions={n: {v: predict(n, v) for v in variants} for n in names}),
              open(os.path.join(root, 'meta.json'), 'w'), indent=1)
    rows = {}
    for rep in range(1, a.reps + 1):
        for name in names:
            for variant in variants:
                sc = dict(SC[name]); out = os.path.join(root, variant, f'{name}_rep{rep}'); sc['_out_dir'] = out
                if os.path.exists(out): sys.exit(f'{out} exists, refusing to overwrite')
                os.makedirs(out); helper = None; tasks = list(sc.get('_helpers', []))
                if '_restart' in sc: tasks.append(f"gate_restart:{os.path.join(out, 'gate.params.yaml')}:{pick(variant, 'nodes/stall_detector_node.py')}:{sc['_restart'][0]}:{sc['_restart'][1]}")
                if tasks:
                    cmd = [sys.executable, os.path.join(HERE, 'r1r2_gate_helper.py'), '--log', os.path.join(out, 'helper.jsonl')] + ['--task=' + t for t in tasks]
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
                json.dump(res, open(os.path.join(out, 'metrics.json'), 'w'), indent=1, default=str); rows[f'{variant}/{name}_rep{rep}'] = res
                print(f"{res['verdict']:8s} {variant:6s} {name:28s} rep{rep} moved={res['moved_total']} after_ev={res['moved_after_event']} gap={res['min_gap_m']} stop_s={res['gate_out_zero_after_event_s']} "
                      f"wins={ {k: v for k, v in res.items() if k.startswith('moved_') and k not in ('moved_total', 'moved_after_event')} } faults={res['gate_fault_reasons'][:2]} arms={res['arm_times'][:3]} ev={res['nav_evidence_seen']} {res['why']}", flush=True)
                json.dump(rows, open(os.path.join(root, 'summary.json'), 'w'), indent=1, default=str)


if __name__ == '__main__':
    main()
