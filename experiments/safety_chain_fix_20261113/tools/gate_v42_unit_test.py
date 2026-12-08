#!/usr/bin/env python3
"""gate_v42_unit_test.py - deterministic in-process tests of the candidate Gate v4.2 (no other ROS process, own ROS_DOMAIN_ID, localhost only).
The candidate file is imported read-only; nodes are created without spinning and methods are called directly (graph queries are replaced by fakes).
Groups: E epoch state file (missing / corrupt / permissions / restart / fault persistence), S shadow numerics (StopZone double vs float32, approach
footprint float32, agreement with tools/shadow_approach.py), C monitor-configuration validation (built from the REAL fixed2 monitor yaml),
F shadow fail-closed (malformed cloud, point bound, overrun, stale, violation, reset), N Nav2 status evidence (no time arming, publisher policy, taint),
Q graph QoS check. Every case records expected vs observed; PASS only if they match.
usage: source /opt/ros/humble/setup.bash; ROS_DOMAIN_ID=219 PYTHONNOUSERSITE=1 python3 tools/gate_v42_unit_test.py <gate_v42.py> <out.json> <tmp_dir>"""
import importlib.util, json, os, shutil, stat, sys, time
os.environ.setdefault('ROS_LOCALHOST_ONLY', '1')
HERE = os.path.dirname(os.path.abspath(__file__)); WS = os.path.dirname(HERE); sys.path.insert(0, HERE)
import numpy as np, yaml
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rcl_interfaces.msg import ParameterValue
from rcl_interfaces.srv import GetParameters
from geometry_msgs.msg import Twist, PolygonStamped, Point32
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from action_msgs.msg import GoalStatusArray, GoalStatus
import shadow_approach as SA

path, out, tmp = sys.argv[1], sys.argv[2], sys.argv[3]
os.makedirs(tmp, exist_ok=True)
spec = importlib.util.spec_from_file_location('gate_v42', path); G = importlib.util.module_from_spec(spec); spec.loader.exec_module(G)
rclpy.init()
FP = '/collision_monitor/approach_footprint'; MP = '/collision_monitor/memory_points'
BASE = dict(depth_mode='disabled', require_lidar_odom=True, require_wheel_odom=False, estimator_odom_topic='', stall_confirm_duration_sec=0.0, startup_ready_hold_sec=0.0,
            latch_safety_faults=True, latch_icp_degraded=True, block_resume_of_fault_goals=True, require_operator_unlatch=False, tf_checks=[''],
            goals_active_at_boot_are_fault_goals=True, nav_status_evidence_required=True, shadow_approach_check=True, footprint_topic=FP, memory_points_topic=MP,
            memory_points_timeout_sec=0.25, monitor_node_name='collision_monitor', nav_status_publisher_nodes=['bt_navigator'])
R = {}; NODES = []


def node(**kw):
    p = dict(BASE); p.update(kw); ov = [Parameter(k, value=v) for k, v in p.items()]
    orig = rclpy.node.Node.__init__
    def init(self, name, **k2): orig(self, name, parameter_overrides=ov, **k2)
    rclpy.node.Node.__init__ = init
    try: n = G.StallDetectorNode()
    finally: rclpy.node.Node.__init__ = orig
    n.timer.cancel(); NODES.append(n); return n


def case(group, name, expected, observed):
    ok = expected == observed
    R.setdefault(group, {})[name] = dict(expected=expected, observed=observed, verdict='PASS' if ok else 'FAIL')


def now(n): return n.get_clock().now().nanoseconds * 1e-9


def chain(n): return n.safety_chain_faults(now(n), False)


def flush(n):                                   # r4 persists fault-time epochs on a writer thread
    if hasattr(n, 'flush_epoch'): n.flush_epoch(2.0)


# ======================================================================== E: epoch state file
def ep(name, prepare=None, **kw):
    d = os.path.join(tmp, 'epoch_' + name); shutil.rmtree(d, ignore_errors=True); os.makedirs(d); f = os.path.join(d, 'gate_epoch_state.json')
    if prepare: prepare(d, f)
    n = node(epoch_state_file=f, **kw)
    faults = [x for x in chain(n) if x.startswith('epoch_state')]
    on_disk = None
    try: on_disk = json.load(open(f)).get('epoch')
    except Exception: pass
    return n, faults, on_disk, d, f

n, fl, disk, d, f = ep('missing'); case('E', 'missing_file_created', ('CREATED', 1, 1, []), (n.epoch_state, n.fault_epoch, disk, fl))
n2 = node(epoch_state_file=f); case('E', 'restart_loads_and_increments', ('LOADED', 2, 2, n.boot_id), (n2.epoch_state, n2.fault_epoch, json.load(open(f))['epoch'], n2.epoch_prev_boot))
n2.note_fault(['test:FAULT'], latch=True); flush(n2); case('E', 'fault_persisted', (3, 3), (n2.fault_epoch, json.load(open(f))['epoch']))
n, fl, disk, *_ = ep('missing_required', epoch_state_require_existing=True); case('E', 'missing_file_required', ('MISSING', 0, ['epoch_state:MISSING']), (n.epoch_state, n.fault_epoch, fl))
n, fl, disk, *_ = ep('corrupt_json', lambda d, f: open(f, 'w').write('{"epoch": 4, "boot'))
case('E', 'corrupt_json', ('CORRUPT', ['epoch_state:CORRUPT:JSONDecodeError'], '{"epoch": 4, "boot'), (n.epoch_state, fl, open(os.path.join(tmp, 'epoch_corrupt_json', 'gate_epoch_state.json')).read()))
for nm, content in (('string_epoch', {'epoch': '4', 'boot_id': 'a'}), ('negative_epoch', {'epoch': -1, 'boot_id': 'a'}), ('bool_epoch', {'epoch': True, 'boot_id': 'a'}),
                    ('missing_boot_id', {'epoch': 4}), ('not_object', [4])):
    n, fl, disk, *_ = ep(nm, lambda d, f, c=content: json.dump(c, open(f, 'w')))
    case('E', nm, ('CORRUPT', ['epoch_state:CORRUPT:fields'], 0), (n.epoch_state, fl, n.fault_epoch))
n, fl, disk, d, f = ep('corrupt_then_fault', lambda d, f: open(f, 'w').write('{"epoch": 4, "boot'))
n.note_fault(['test:FAULT'], latch=True); flush(n)
case('E', 'corrupt_file_not_overwritten_by_later_fault', ('{"epoch": 4, "boot', True), (open(f).read(), any(x.startswith('epoch_state:CORRUPT') for x in chain(n))))
n, fl, disk, d, f = ep('unreadable', lambda d, f: (json.dump({'epoch': 4, 'boot_id': 'a'}, open(f, 'w')), os.chmod(f, 0)))
case('E', 'unreadable_file', ('READ_FAILED', ['epoch_state:READ_FAILED:PermissionError']), (n.epoch_state, fl)); os.chmod(f, 0o644)
n, fl, disk, d, f = ep('dir_readonly', lambda d, f: (json.dump({'epoch': 4, 'boot_id': 'a'}, open(f, 'w')), os.chmod(d, 0o555)))
case('E', 'directory_not_writable', ('WRITE_FAILED', 5, ['epoch_state:WRITE_FAILED:PermissionError'], 4), (n.epoch_state, n.fault_epoch, fl, json.load(open(f))['epoch'])); os.chmod(d, 0o755)
n, fl, disk, d, f = ep('path_is_dir', lambda d, f: os.makedirs(f))
case('E', 'path_is_directory', ('READ_FAILED', ['epoch_state:READ_FAILED:IsADirectoryError']), (n.epoch_state, fl))
n, fl, disk, d, f = ep('stale_tmp', lambda d, f: (json.dump({'epoch': 7, 'boot_id': 'a'}, open(f, 'w')), open(f + '.tmp', 'w').write('garbage')))
case('E', 'leftover_tmp_ignored', ('LOADED', 8, [], 8), (n.epoch_state, n.fault_epoch, fl, disk))
n, fl, disk, d, f = ep('rollback', lambda d, f: json.dump({'epoch': 2, 'boot_id': 'old'}, open(f, 'w')))
case('E', 'rollback_not_detectable_locally', ('LOADED', 3, 'old'), (n.epoch_state, n.fault_epoch, n.epoch_prev_boot))
# write failure during operation (directory made read-only after start) -> fault
n, fl, disk, d, f = ep('write_fail_runtime'); os.chmod(d, 0o555); n.note_fault(['test:FAULT'], latch=True); flush(n); fl2 = [x for x in chain(n) if x.startswith('epoch_state')]; os.chmod(d, 0o755)
case('E', 'write_failure_during_operation', ['epoch_state:WRITE_FAILED:PermissionError'], fl2)

# ======================================================================== S: shadow numerics
f32 = lambda x: float(np.float32(x))
def rect(hx, hy, as_f32):
    c = (lambda v: f32(v)) if as_f32 else float
    return [(c(hx), c(hy)), (c(hx), c(-hy)), (c(-hx), c(-hy)), (c(-hx), c(hy))]
AP32 = rect(0.19, 0.14, True)
model_prod = dict(stop=[(rect(0.19, 0.14, False), 1)], approach=[(AP32, 1, 1.0, 0.05)])
model_sz15_d = dict(stop=[(rect(0.19, 0.15, False), 1)], approach=[(AP32, 1, 1.0, 0.05)])
model_sz15_f = dict(stop=[(rect(0.19, 0.15, True), 1)], approach=[(AP32, 1, 1.0, 0.05)])
P_edge = np.array([[0.0, f32(0.15)], [0.05, f32(0.15)]])           # float32 point exactly on float32(0.15) = 0.15000000596 > 0.15 (double)
P_in = np.array([[0.0, f32(0.1499999)], [0.05, f32(0.1499999)]])
case('S', 'stopzone_015_edge_double_vertices', 1.0, G._shadow_ratio(P_edge, 0.15, 0.0, model_sz15_d))
case('S', 'stopzone_015_edge_float32_vertices_would_stop', 0.0, G._shadow_ratio(P_edge, 0.15, 0.0, model_sz15_f))
case('S', 'stopzone_015_inside_both', (0.0, 0.0), (G._shadow_ratio(P_in, 0.15, 0.0, model_sz15_d), G._shadow_ratio(P_in, 0.15, 0.0, model_sz15_f)))
P014 = np.array([[0.0, f32(0.14)], [0.05, f32(0.14)]])
case('S', 'approach_edge_014_float32_inside', 0.0, G._shadow_ratio(P014, 0.15, 0.0, model_prod))     # top edge inclusive in Humble's rule, float32 vertex
rng = np.random.default_rng(42); diff = 0; N = 3000
for _ in range(N):
    k = int(rng.integers(0, 4)); P = np.column_stack([rng.uniform(-0.6, 0.8, k), rng.uniform(-0.5, 0.5, k)]).astype(np.float32).astype(np.float64)
    v, w = [(0.15, 0.0), (0.0, 0.5), (0.1, 0.3), (0.0, -0.5)][int(rng.integers(0, 4))]
    a = G._shadow_ratio(P, v, w, model_prod); b = SA.memory_only_ratio(P, v, w)
    diff += int(abs(a - b) > 1e-9)
case('S', 'agrees_with_offline_validated_model_random3000', 0, diff)

# ======================================================================== C: monitor configuration (from the real fixed2 yaml)
Y = yaml.safe_load(open(os.path.join(WS, 'fixed2', 'config', 'collision_monitor_limo.yaml')))['collision_monitor']['ros__parameters']
def pv(v):
    return ParameterValue() if v is None else Parameter('x', value=v).get_parameter_value()
class Fut:
    def __init__(s, vals): s.r = GetParameters.Response(values=[pv(v) for v in vals])
    def result(s): return s.r
def lookup(Yd, name):
    cur = Yd
    for k in name.split('.'):
        if not isinstance(cur, dict) or k not in cur: return None
        cur = cur[k]
    return [float(x) for x in cur] if name.endswith('.points') else cur
def validate(Yd, **kw):
    n = node(**kw); d = {k: lookup(Yd, k) for k in ('polygons', 'observation_sources', 'base_shift_correction', 'base_frame_id')}
    polys, srcs = list(d['polygons']), list(d['observation_sources'])
    names = [f'{p}.{k}' for p in polys for k in ('type', 'action_type', 'points', 'max_points', 'time_before_collision', 'simulation_time_step', 'footprint_topic', 'enabled')]
    names += [f'{x}.{k}' for x in srcs for k in ('type', 'topic', 'enabled')]
    n._cm_set(n._cm_build(d, polys, srcs, {x: lookup(Yd, x) for x in names}))   # run 3: validation is a pure method (the live read is staged, see the candidate)
    return n
import copy
n = validate(Y); m = n.cm_cfg
case('C', 'production_yaml_model', (None, 1, 1, 0, []), (n.cm_err, len(m['stop']), len(m['approach_from_topic']), len(m['approach']), m['ignored']))
case('C', 'stopzone_vertices_are_yaml_doubles', [(0.19, 0.14), (0.19, -0.14), (-0.19, -0.14), (-0.19, 0.14)], m['stop'][0][0])
fp = PolygonStamped(); fp.polygon.points = [Point32(x=x, y=y) for x, y in ((0.19, 0.14), (0.19, -0.14), (-0.19, -0.14), (-0.19, 0.14))]; n.cb_footprint(fp)
case('C', 'approach_vertices_are_footprint_float32', AP32, n.shadow_model()['approach'][0][0])
for nm, mut, exp in (('base_shift_true', lambda y: y.__setitem__('base_shift_correction', True), 'CONFIG_UNSUPPORTED:base_shift_correction=True'),
                     ('stop_circle', lambda y: y['StopZone'].__setitem__('type', 'circle'), 'CONFIG_UNSUPPORTED:StopZone:circle/stop'),
                     ('memory_topic_drift', lambda y: y['memory'].__setitem__('topic', '/collision_monitor/memory_points_other'), f'MEMORY_SOURCE_NOT_CONFIGURED:{MP}'),
                     ('memory_disabled', lambda y: y['memory'].__setitem__('enabled', False), f'MEMORY_SOURCE_NOT_CONFIGURED:{MP}'),
                     ('memory_source_removed', lambda y: y.__setitem__('observation_sources', ['scan', 'depth']), f'MEMORY_SOURCE_NOT_CONFIGURED:{MP}'),
                     ('footprint_topic_other', lambda y: y['FootprintApproach'].__setitem__('footprint_topic', '/other_fp'), 'CONFIG_UNSUPPORTED:FootprintApproach:footprint_topic=/other_fp'),
                     ('max_points_missing', lambda y: y['StopZone'].pop('max_points'), 'CONFIG_UNSUPPORTED:StopZone:max_points=None'),
                     ('base_frame_other', lambda y: y.__setitem__('base_frame_id', 'base_link'), 'CONFIG_UNSUPPORTED:base_frame_id=base_link'),
                     ('approach_without_footprint_topic', lambda y: y['FootprintApproach'].pop('footprint_topic'), 'CONFIG_UNSUPPORTED:FootprintApproach:approach_without_footprint_topic'),
                     ('slowzone_enabled_is_ignored', lambda y: y.__setitem__('polygons', ['FootprintApproach', 'StopZone', 'SlowZone']), None)):
    y2 = copy.deepcopy(Y); mut(y2); n = validate(y2); case('C', nm, exp, n.cm_err)
n = node(); n.cm_boot_mono -= 10.0; n.cm_watch(); case('C', 'no_parameter_response_within_timeout', 'shadow:CONFIG_UNAVAILABLE', next((x for x in chain(n) if 'CONFIG' in x), None))
n = validate(Y); n.cm_ok_mono -= 10.0; n.cm_watch(); case('C', 'parameter_reads_stop_later', ('shadow:CONFIG_UNAVAILABLE:stale', None), (next((x for x in chain(n) if 'CONFIG' in x), None), n.cm_cfg))

# ======================================================================== F: shadow fail-closed
def cloud(pts, frame='base_footprint'):
    h = Header(frame_id=frame); return point_cloud2.create_cloud_xyz32(h, [(float(x), float(y), 0.0) for x, y in pts])
def tw(v, w=0.0): m = Twist(); m.linear.x, m.angular.z = v, w; return m
def ready_shadow(**kw):
    n = validate(Y, **kw); n.cb_footprint(fp); return n
def stream(n, dur, inp=None, mem=None):     # monitor outputs at 20 Hz (the real monitor publishes at the input rate); optional input / memory alongside
    for _ in range(int(dur / 0.05)):
        time.sleep(0.05)
        if mem is not None: n.cb_memory_points(cloud(mem))
        if inp is not None: n.cb_monitor_input(tw(inp))
        n.cb_cmd_raw(tw(0.15))
def step(n, pts, vin, vout, k=1):
    for _ in range(k):
        n.cb_memory_points(cloud(pts)); n.cb_monitor_input(tw(vin)); n.cb_cmd_raw(tw(vout))
# run 2: TWO points (Humble approach loop needs points_inside > max_points = 1; run 1 used one point, which the monitor never limits before contact)
PP = [(0.25, 0.0), (0.25, 0.01)]
n = ready_shadow(); step(n, PP, 0.15, 0.0, 3); ok_zero = [x for x in chain(n) if x.startswith(('shadow', 'collision_monitor:MEMORY'))]
step(n, PP, 0.15, 0.15, 2); viol = [x for x in chain(n) if x.startswith(('shadow', 'collision_monitor:MEMORY'))]
case('F', 'violation_point_in_path', ([], ['collision_monitor:MEMORY_NOT_APPLIED_SHADOW']), (ok_zero, viol))
n = ready_shadow(); step(n, [(0.25, 0.0)], 0.15, 0.15, 3); case('F', 'single_point_ahead_not_limited_by_humble', [], [x for x in chain(n) if x.startswith(('shadow', 'collision_monitor:MEMORY'))])
n = ready_shadow(); step(n, [(2.0, 1.0)], 0.15, 0.15, 3); case('F', 'no_violation_point_far', [], [x for x in chain(n) if x.startswith(('shadow', 'collision_monitor:MEMORY'))])
n = ready_shadow(); step(n, [], 0.15, 0.15, 3); case('F', 'no_violation_empty_cloud', [], [x for x in chain(n) if x.startswith(('shadow', 'collision_monitor:MEMORY'))])
n = ready_shadow(); bad = cloud([(0.3, 0.0)]); bad.data = bad.data[:5]; n.cb_memory_points(bad)
case('F', 'malformed_cloud_is_error', 'shadow:ERROR:memory_points:', next((x[:len('shadow:ERROR:memory_points:')] for x in chain(n) if x.startswith('shadow:ERROR')), None))
n = ready_shadow(shadow_max_points=2000); n.cb_memory_points(cloud([(3.0 + i * 1e-4, 2.0) for i in range(2500)]))
case('F', 'too_many_points_not_evaluated', 'shadow:TOO_MANY_POINTS:2500', next((x for x in chain(n) if 'TOO_MANY' in x), None))
n = ready_shadow(shadow_budget_ms=1e-6); step(n, [(1.5, 0.5)], 0.15, 0.15, 3); case('F', 'compute_overrun', True, 'shadow:OVERRUN' in chain(n))
n = ready_shadow(); step(n, [(1.5, 0.5)], 0.15, 0.15, 1); n.mon_in = [(t - 1.0, v, w) for t, v, w in n.mon_in]; n.cb_cmd_raw(tw(0.15)); stream(n, 0.4, mem=[(1.5, 0.5)])
case('F', 'stale_no_recent_input', 'shadow:STALE:no_recent_input', next((x for x in chain(n) if 'STALE' in x), None))
n = node(); n.cb_footprint(fp); n.cb_memory_points(cloud([(1.5, 0.5)])); n.cb_monitor_input(tw(0.15)); n.cb_cmd_raw(tw(0.15)); stream(n, 0.4, inp=0.15, mem=[(1.5, 0.5)])
case('F', 'stale_no_model', 'shadow:STALE:no_model', next((x for x in chain(n) if 'STALE' in x), None))
n = ready_shadow(); n.cb_memory_points(cloud([(1.5, 0.5)])); time.sleep(0.3); n.cb_monitor_input(tw(0.15)); n.cb_cmd_raw(tw(0.15)); stream(n, 0.4, inp=0.15)
case('F', 'stale_memory_older_than_timeout', 'shadow:STALE:no_memory', next((x for x in chain(n) if 'STALE' in x), None))
# STALE after an earlier unverifiable episode that ended without a zero output (run gatev42r2_live_20261115, O_server_first_history rep1)
n = node(); n.cb_footprint(fp); n.cb_memory_points(cloud([(1.5, 0.5)])); n.cb_monitor_input(tw(0.15)); n.cb_cmd_raw(tw(0.15))   # no model yet -> unverifiable
n.cm_cfg = validate(Y).cm_cfg; n.cm_err = None; time.sleep(0.5)                                                              # output stops (no zero message)
n.cb_memory_points(cloud([(1.5, 0.5)])); n.cb_cmd_raw(tw(0.15))                                                             # new episode: output before its input
case('F', 'stale_timer_restarts_after_output_gap', not ('shadow_last_out' in open(path).read()), any('STALE' in x for x in chain(n)))   # r2/r1: false STALE (True); r3: none
n = ready_shadow(); n.cb_memory_points(cloud([(3.0, 2.0)] * 2500)); n.state = G.STATE_FAILSAFE_SENSOR_TIMEOUT
n.cb_reset_latch(None, type('R', (), {'success': None, 'message': ''})()); case('F', 'reset_clears_then_reevaluates', (None, 'TOO_MANY_POINTS:2500'), (n.shadow_err, (n.cb_memory_points(cloud([(3.0, 2.0)] * 2500)), n.shadow_err)[1]))

# ======================================================================== N: Nav2 status evidence (no time arming, publisher policy)
class EP:
    def __init__(s, node, dur=DurabilityPolicy.TRANSIENT_LOCAL, rel=ReliabilityPolicy.RELIABLE):
        s.node_name = node; s.qos_profile = QoSProfile(depth=1, durability=dur, reliability=rel)
def set_graph(n, pubs, subs=None):
    n.get_publishers_info_by_topic = lambda tp, _p=pubs: list(_p) if 'status' in tp else [EP('obstacle_memory_node', DurabilityPolicy.VOLATILE)]
    n.get_subscriptions_info_by_topic = lambda tp, _s=subs: list(_s) if _s is not None else [EP('collision_monitor', DurabilityPolicy.VOLATILE, ReliabilityPolicy.BEST_EFFORT)]
    n.graph_check()
def feed(n):
    t = now(n); n.latest_cmd = Twist(); n.last_cmd_sim_t = t
    n.last_scan_sim_t = t; n.streams['scan'].on(t, t); n.last_lidar_sim_t = t; n.streams['lidar_odom'].on(t, t); n.last_icp_diag_sim_t = t; n.last_icp_inliers = 300.0
def status(ids):
    a = GoalStatusArray()
    for i in ids:
        g = GoalStatus(); g.goal_info.goal_id.uuid = list(bytes([i]) + bytes(15)); g.status = 2; a.status_list.append(g)
    return a
def ev(n):
    feed(n); n.control_loop(); return (n.nav_evidence_state, n.nav_detail)
n = node(shadow_approach_check=False); set_graph(n, []); case('N', 'no_publisher', ('UNKNOWN', 'NO_PUBLISHER'), ev(n))
set_graph(n, [EP('bt_navigator')]); r1 = ev(n); time.sleep(5.5); r2 = ev(n)
case('N', 'publisher_never_publishes_no_time_arming_5p5s', (('UNKNOWN', 'NO_SAMPLE'), ('UNKNOWN', 'NO_SAMPLE'), 'INITIALIZING'), (r1, r2, G.STATE_NAMES[n.state]))
n.cb_nav_status(status([])); case('N', 'empty_array_from_allowed_node', ('OBSERVED', ''), ev(n))
n = node(shadow_approach_check=False); set_graph(n, [EP('bt_navigator')]); n.cb_nav_status(status([7])); e = ev(n)
case('N', 'first_sample_with_active_goal_is_fault_goal', (('OBSERVED', ''), 1, ['fault_goal_ended']), (e, len(n.fault_goals), [k for k in ('fault_goal_ended',) if True]))
n = node(shadow_approach_check=False); set_graph(n, [EP('bt_navigator', DurabilityPolicy.VOLATILE)]); n.cb_nav_status(status([])); case('N', 'volatile_publisher', ('UNKNOWN', 'PUBLISHER_QOS'), ev(n))
n = node(shadow_approach_check=False); set_graph(n, [EP('bt_navigator'), EP('status_impostor')]); n.cb_nav_status(status([])); case('N', 'unexpected_publisher', ('UNKNOWN', 'UNEXPECTED_PUBLISHER:status_impostor'), ev(n))
# taint: goal 7 active (fault goal); impostor appears and sends an empty array; it must not clear goal 7; after it leaves a NEW sample is required
n = node(shadow_approach_check=False); set_graph(n, [EP('bt_navigator')]); n.cb_nav_status(status([7])); ev(n)
set_graph(n, [EP('bt_navigator'), EP('status_impostor')]); n.cb_nav_status(status([])); a1 = (len(n.active_goals), ev(n), 'nav_status:UNEXPECTED_PUBLISHER' in chain(n))
set_graph(n, [EP('bt_navigator')]); a2 = ev(n); n.cb_nav_status(status([7])); a3 = (ev(n), len(n.fault_goals))
case('N', 'impostor_cannot_clear_fault_goal', ((1, ('UNKNOWN', 'UNEXPECTED_PUBLISHER:status_impostor'), True), ('UNKNOWN', 'NO_SAMPLE'), (('OBSERVED', ''), 1)), (a1, a2, a3))
if hasattr(G, '_collision_ratio_vec'):        # v4.2 r2 only: unresolved DDS node name (seen right after a Gate restart in run gatev42_live_20261115)
    n = node(shadow_approach_check=False); set_graph(n, [EP('_NODE_NAME_UNKNOWN_')]); n.cb_nav_status(status([])); u1 = ev(n)
    set_graph(n, [EP('bt_navigator')]); u2 = ev(n)
    case('N', 'r2_unresolved_name_sample_held_then_used', (('UNKNOWN', 'PUBLISHER_UNRESOLVED'), ('OBSERVED', '')), (u1, u2))
    n = node(shadow_approach_check=False); set_graph(n, [EP('_NODE_NAME_UNKNOWN_')]); n.cb_nav_status(status([])); set_graph(n, [EP('status_impostor')]); u3 = ev(n)
    set_graph(n, [EP('bt_navigator')]); u4 = ev(n)
    case('N', 'r2_unresolved_then_unexpected_sample_discarded', (('UNKNOWN', 'UNEXPECTED_PUBLISHER:status_impostor'), ('UNKNOWN', 'NO_SAMPLE')), (u3, u4))
    n = node(shadow_approach_check=False); set_graph(n, [EP('_NODE_NAME_UNKNOWN_')]); n.cb_nav_status(status([7])); set_graph(n, [EP('bt_navigator')]); ev(n)
    case('N', 'r2_held_sample_with_active_goal_becomes_fault_goal', 1, len(n.fault_goals))
    rng = np.random.default_rng(7); mism = 0
    for i in range(2000):
        k = int(rng.integers(1, 8)); P = np.column_stack([rng.uniform(-0.6, 0.8, k), rng.uniform(-0.5, 0.5, k)]).astype(np.float32).astype(np.float64)
        v, w = [(0.15, 0.0), (0.0, 0.5), (0.1, 0.3), (0.0, -0.5), (0.05, -0.2)][i % 5]
        mism += int(G._collision_ratio(P, v, w, AP32, 1, 1.0, 0.05) != G._collision_ratio_vec(P, v, w, AP32, 1, 1.0, 0.05))
    case('S', 'r2_vectorised_equals_loop_random2000', 0, mism)
n = node(shadow_approach_check=False); set_graph(n, [EP('bt_navigator')]); case('N', 'attest_service_absent', False, any(s[0] == '/stall_detector/attest_nav_idle' for s in n.get_service_names_and_types_by_node(n.get_name(), n.get_namespace())))

# ======================================================================== Q: graph QoS check (monitor side)
n = node(shadow_approach_check=False)
set_graph(n, [EP('bt_navigator')], subs=[EP('collision_monitor', DurabilityPolicy.VOLATILE, ReliabilityPolicy.RELIABLE)])
n.get_publishers_info_by_topic = lambda tp: [EP('bt_navigator')] if 'status' in tp else [EP('obstacle_memory_node', DurabilityPolicy.VOLATILE, ReliabilityPolicy.BEST_EFFORT)]; n.graph_check()
case('Q', 'reliable_subscriber_best_effort_publisher', True, any(x.startswith('collision_monitor:QOS_INCOMPATIBLE') for x in n.graph_faults))
set_graph(n, [EP('bt_navigator')], subs=[EP('some_other_node')]); case('Q', 'monitor_not_subscribed', True, any(x.startswith('collision_monitor:NOT_SUBSCRIBED') for x in n.graph_faults))
set_graph(n, [EP('bt_navigator')]); case('Q', 'best_effort_volatile_monitor_compatible', [], n.graph_faults)

tot = {}
for g_, cs in R.items():
    for c in cs.values(): tot[c['verdict']] = tot.get(c['verdict'], 0) + 1
json.dump(dict(gate=path, results=R, totals=tot), open(out, 'w'), indent=1, default=str)
for g_, cs in R.items():
    for k, c in cs.items(): print(f"{c['verdict']:5s} {g_} {k}" + ('' if c['verdict'] == 'PASS' else f"  expected={c['expected']} observed={c['observed']}"))
print(tot)
for n in NODES: n.destroy_node()
rclpy.shutdown()
