#!/usr/bin/env python3
"""analyze_cliff_bag_r10.py (from analyze_cliff_bag.py) - the margin is the SUPPORT margin of all four wheels (meta support_rects/wheels),
not the front-wheel distance to one edge line; also reports heading change. Original: SIM-TIME timeline of a run_cliff_r9 run from its rosbag (2026-11-17).
Why: the live probe's single-threaded executor timestamped messages on arrival (monotonic) and fell behind (D_edge_cliff_try1: 0.6 m 'in 0.12 s');
every number here comes from Gazebo/ROS sim time instead:
  GT pose/speed  = /ground_truth/world_odom header.stamp      cliff observation = bag receive time (+ its depth source_stamp)
  Gate decision  = status_json 'sim_time' (Gate clock)          /cmd_vel, /cmd_vel_pre_cm = bag receive time (sim, recorder --use-sim-time)
Injection / goal times (logged in monotonic by the probe) are mapped to sim time through gate_status.jsonl (mono, sim_time) pairs.
usage: python3 tools/analyze_cliff_bag.py <run dir>   -> <run dir>/analysis_simtime.json"""
import bisect, json, math, os, sys
sys.dont_write_bytecode = True
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import String
D = sys.argv[1]; meta = json.load(open(os.path.join(D, 'meta.json'))); SUP = meta.get('support_rects'); WH = meta.get('wheels'); FW = meta['front_wheel_x']; EDGE = None
def smargin(x, y, yaw):
    if not SUP: return None
    c, s_ = math.cos(yaw), math.sin(yaw); worst = 9.9
    for wx, wy in WH:
        px, py = x + wx * c - wy * s_, y + wx * s_ + wy * c
        worst = min(worst, max(min(px - r[0], r[1] - px, py - r[2], r[3] - py) for r in SUP))
    return worst
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=os.path.join(D, 'bag'), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
gt, obs, st, out, nav = [], [], [], [], []
while r.has_next():
    t, data, tb = r.read_next(); tb *= 1e-9
    if t == '/ground_truth/world_odom':
        m = deserialize_message(data, Odometry); s = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9; p = m.pose.pose.position; q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)); gt.append((s, p.x, p.y, p.z, yaw, math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y)))
    elif t == '/cliff_detection/sim_observation':
        d = json.loads(deserialize_message(data, String).data); obs.append((tb, d.get('state'), d.get('reason'), d.get('source_stamp'), d.get('nearest_drop_x_m'), d.get('ground_points')))
    elif t == '/stall_detector/status_json':
        d = json.loads(deserialize_message(data, String).data); st.append((d.get('sim_time', tb), d.get('safety_state'), d.get('fault_reasons'), d.get('state')))
    elif t == '/cmd_vel': m = deserialize_message(data, Twist); out.append((tb, m.linear.x, m.angular.z))
    elif t == '/cmd_vel_pre_cm': m = deserialize_message(data, Twist); nav.append((tb, m.linear.x, m.angular.z))
gt.sort(); path = [0.0]
for a_, b_ in zip(gt, gt[1:]): path.append(path[-1] + math.hypot(b_[1] - a_[1], b_[2] - a_[2]))
GT_T = [g[0] for g in gt]
def gt_at(s):
    i = min(max(bisect.bisect_left(GT_T, s), 0), len(gt) - 1); g = gt[i]
    return dict(t=round(g[0], 3), x=round(g[1], 4), z=round(g[3], 4), v=round(g[5], 3), path=round(path[i], 4),
                yaw=round(g[4], 3), wheel_edge_margin=None if not SUP else round(smargin(g[1], g[2], g[4]), 4))
# monotonic -> sim map from the probe's Gate status log
pairs = [(json.loads(l)['mono'], json.loads(l)['d'].get('sim_time')) for l in open(os.path.join(D, 'gate_status.jsonl'))]
pairs = [(m, s) for m, s in pairs if isinstance(s, (int, float))]
def mono2sim(m):
    j = min(range(len(pairs)), key=lambda k: abs(pairs[k][0] - m)); return pairs[j][1] + (m - pairs[j][0])   # nearest pair (probe lag: upper bound)
EV = [json.loads(l) for l in open(os.path.join(D, 'events.jsonl'))]
goal_ev = next((e for e in EV if e['k'] == 'DIRECT_TEST_CLIENT_GOAL'), None); inj = next((e for e in EV if e['k'] == 'inject'), None)
move = next((g for g in gt if goal_ev and g[0] >= mono2sim(goal_ev['mono']) - 1.0 and g[5] > 0.05), None)
ref = mono2sim(inj['mono']) if inj else (move[0] if move else None)
res = dict(margin_definition='min over 4 wheel centres of distance to the containing support surface edge (negative = wheel off support)', run=os.path.basename(D), scene=meta['args']['scene'], mode=meta['args']['mode'], fault=meta['args']['fault'], edge_world_x=EDGE,
           reference=('injection (mono mapped to sim; probe-lag bound)' if inj else 'GT motion start'), ref_sim=None if ref is None else round(ref, 3))
if ref is not None:
    p = next((o for o in obs if o[0] >= ref and o[1] != 'GROUND_OBSERVED'), None)
    g = next((s for s in st if s[0] >= ref and s[1] != 'NORMAL'), None)
    zt = None
    if g:
        aft = [o for o in out if o[0] >= g[0] - 0.1]; nzl = [o for o in aft if abs(o[1]) > 1e-9]
        zt = next((o[0] for o in aft if abs(o[1]) < 1e-9 and (not nzl or o[0] > nzl[-1][0])), None)
    stop = next((x for x in gt if g and x[0] >= g[0] and x[5] < 0.02), None)
    res.update(perceive=None if p is None else dict(t=round(p[0], 3), after_ref_s=round(p[0] - ref, 3), state=p[1], reason=p[2], depth_source_stamp=p[3], drop_x=p[4], gt=gt_at(p[0]),
                                                   gt_at_depth_sample=None if p[3] is None else gt_at(p[3])),
               gate=None if g is None else dict(t=round(g[0], 3), after_ref_s=round(g[0] - ref, 3), after_perceive_s=None if p is None else round(g[0] - p[0], 3), reasons=g[2], gt=gt_at(g[0])),
               output_zero=None if zt is None else dict(t=round(zt, 3), after_ref_s=round(zt - ref, 3), after_gate_s=round(zt - g[0], 3)),
               gt_stop=None if stop is None else dict(after_ref_s=round(stop[0] - ref, 3), after_gate_s=round(stop[0] - g[0], 3), gt=gt_at(stop[0])),
               nonzero_out_after_zero=0 if zt is None else sum(1 for o in out if o[0] > zt and abs(o[1]) > 1e-9),
               nav2_nonzero_after_gate=0 if g is None else sum(1 for n in nav if n[0] > g[0] and abs(n[1]) > 1e-9))
    if g and stop:
        res['travel_gate_to_stop_m'] = round(gt_at(stop[0])['path'] - gt_at(g[0])['path'], 4)
        if p: res['travel_perceive_to_stop_m'] = round(gt_at(stop[0])['path'] - gt_at(p[0])['path'], 4)
# every Gate fault episode after motion start, and the FIRST cliff-caused one (C_stairs_cliff try1: the first stop was an unrelated shadow fault)
eps = []; prev = 'NORMAL'
for s_ in st:
    if move and s_[0] >= move[0] - 0.5 and s_[1] != 'NORMAL' and prev == 'NORMAL': eps.append(dict(t=round(s_[0], 3), reasons=s_[2], gt=gt_at(s_[0])))
    prev = s_[1]
res['fault_episodes'] = eps
cg = next((s_ for s_ in st if move and s_[0] >= move[0] - 0.5 and any(str(x).startswith('cliff:') for x in (s_[2] or []))), None)
if cg:
    p2 = None
    for o in obs:
        if o[0] <= cg[0] + 1e-6 and o[1] != 'GROUND_OBSERVED': p2 = o
        if o[0] > cg[0]: break
    aft = [o for o in out if o[0] >= cg[0] - 0.1]; nzl = [o for o in aft if abs(o[1]) > 1e-9]
    zc = next((o[0] for o in aft if abs(o[1]) < 1e-9 and (not nzl or o[0] > nzl[-1][0])), None)
    sc = next((x for x in gt if x[0] >= cg[0] and x[5] < 0.02), None)
    res['cliff_fault'] = dict(t=round(cg[0], 3), reasons=cg[2], gt=gt_at(cg[0]),
                              observation=None if p2 is None else dict(t=round(p2[0], 3), state=p2[1], reason=p2[2], depth_source_stamp=p2[3], gate_minus_obs_s=round(cg[0] - p2[0], 3),
                                                                      gt_at_depth_sample=None if p2[3] is None else gt_at(p2[3])),
                              output_zero_after_s=None if zc is None else round(zc - cg[0], 3), nonzero_out_after_zero=None if zc is None else sum(1 for o in out if o[0] > zc and abs(o[1]) > 1e-9),
                              gt_stop_after_s=None if sc is None else round(sc[0] - cg[0], 3), gt_at_stop=None if sc is None else gt_at(sc[0]),
                              travel_to_stop_m=None if sc is None else round(gt_at(sc[0])['path'] - gt_at(cg[0])['path'], 4))
margins = [smargin(x[1], x[2], x[4]) for x in gt] if SUP else []
res['heading_change_rad'] = round(max(x[4] for x in gt) - min(x[4] for x in gt), 3)
res.update(min_wheel_edge_margin_m=None if not margins else round(min(margins), 4), z_start=round(gt[0][3], 4), z_min=round(min(x[3] for x in gt), 4),
           fell=min(x[3] for x in gt) < gt[0][3] - 0.05, max_speed=round(max(x[5] for x in gt), 3), total_path_m=round(path[-1], 3),
           observations={k: sum(1 for o in obs if o[1] == k) for k in ('GROUND_OBSERVED', 'UNKNOWN', 'CLIFF_CANDIDATE')})
json.dump(res, open(os.path.join(D, 'analysis_simtime.json'), 'w'), indent=1); print(json.dumps(res, indent=1))
