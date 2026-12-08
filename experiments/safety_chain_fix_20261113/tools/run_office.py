#!/usr/bin/env python3
"""Office + LIMO Gazebo regression run (headless). Starts the generated launch, (optionally) the simulation supervisor, then explore_lite;
records a rosbag + event log, injects scenario actions and computes metrics from GROUND TRUTH poses where possible.
Start through run_office.sh (sources /opt/ros/humble, capstone_ws/install/local_setup.bash, ~/rmf_demos_humble/env.sh).
Outputs: runs/<run_id>/office_<variant>/<scenario>[_repN]/{bag, events.jsonl, result.json, logs/}. Only processes of this run are signalled."""
import argparse, json, math, os, signal, subprocess, sys, time
SCEN = {
    # name: list of (seconds after explore start, action, argument)
    'explore': [],
    'memory_kill': [(15.0, 'KILL', 'obstacle_memory_node.py'), (45.0, 'approve', '')],                                   # unrecoverable: approval must be refused
    'memory_hang_recover': [(15.0, 'STOP', 'obstacle_memory_node.py'), (21.0, 'CONT', 'obstacle_memory_node.py'), (50.0, 'approve', '')],
    'odom_tf_loss_recover': [(15.0, 'STOP', 'odom_tf_relay_node'), (21.0, 'CONT', 'odom_tf_relay_node'), (50.0, 'approve', '')],
    'low_box': [(8.0, 'spawn_box_ahead', '0.9'), (60.0, 'remove_box', '')],                                                # Depth-only obstacle (0.10 m high) put on the path, later really removed
}
ap = argparse.ArgumentParser(); ap.add_argument('--variant', required=True); ap.add_argument('--run-id', required=True); ap.add_argument('--scenario', required=True, choices=sorted(SCEN))
ap.add_argument('--domain', default='183'); ap.add_argument('--boot', type=float, default=55.0); ap.add_argument('--duration', type=float, default=150.0); ap.add_argument('--rep', default='')
ap.add_argument('--supervisor', choices=['on', 'off'], default=None)
a = ap.parse_args(); sup_on = (a.supervisor == 'on') if a.supervisor else (a.variant == 'fixed2')
os.environ.update(ROS_DOMAIN_ID=a.domain, ROS_LOCALHOST_ONLY='1', PYTHONDONTWRITEBYTECODE='1', PYTHONNOUSERSITE='1', IGN_PARTITION=f'safety_{a.domain}_{os.getpid()}')
import numpy as np, rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); REPO = os.path.dirname(os.path.dirname(WS))
OUT = os.path.join(WS, 'runs', a.run_id, f'office_{a.variant}', a.scenario + (f'_rep{a.rep}' if a.rep else ''))
if os.path.exists(OUT): sys.exit(f'{OUT} exists, refusing to overwrite')
os.makedirs(os.path.join(OUT, 'logs')); procs = {}
LIMO_R = 0.195            # circumscribed radius of the body rectangle (0.161 x 0.11)


def spawn(tag, cmd):
    procs[tag] = subprocess.Popen(cmd, stdout=open(os.path.join(OUT, 'logs', tag + '.log'), 'w'), stderr=subprocess.STDOUT, start_new_session=True, stdin=subprocess.DEVNULL)


def own_pids(needle):
    """pids of THIS run only: command line contains `needle` and the process environment carries this run's IGN_PARTITION"""
    out = []
    for pid in filter(str.isdigit, os.listdir('/proc')):
        try:
            if needle not in open(f'/proc/{pid}/cmdline', 'rb').read().decode(errors='ignore').replace('\0', ' '): continue
            if f'IGN_PARTITION={os.environ["IGN_PARTITION"]}' in open(f'/proc/{pid}/environ', 'rb').read().decode(errors='ignore'): out.append(int(pid))
        except Exception: pass
    return out


def yaw_of(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Obs(Node):
    def __init__(s):
        super().__init__('safety_office_observer'); s.ev = []; s.t0 = time.monotonic(); s.state = None; s.goals = {}; s.gt = None; s.tiny = {}; s.mem = None; s.sup = None; s.box = None; s.memblk = None
        S = s.create_subscription
        S(String, '/stall_detector/status_json', s.on_gate, 10); S(String, '/collision_monitor/memory_status', s.on_mem, 10); S(String, '/sim_supervisor/status', s.on_sup, 10)
        for topic, key in (('/cmd_vel', 'gate_out'), ('/cmd_vel_raw', 'cm_out'), ('/cmd_vel_pre_cm', 'nav_cmd')):
            S(Twist, topic, (lambda k: lambda m: s.log(k, v=round(m.linear.x, 4), w=round(m.angular.z, 4)))(key), 20)
        S(LaserScan, '/scan', s.on_scan, qos_profile_sensor_data); S(Odometry, '/ground_truth/world_odom', s.on_gt, 20); S(TFMessage, '/tf', s.on_tf, 50)
        S(GoalStatusArray, '/navigate_to_pose/_action/status', s.on_goals, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
    def t(s): return round(time.monotonic() - s.t0, 3)
    def log(s, k, **kw): s.ev.append(dict(t=s.t(), k=k, **kw))
    def on_gate(s, m):
        try: d = json.loads(m.data)
        except Exception: return
        if d.get('state') != s.state:
            s.state = d.get('state'); s.log('gate_state', state=s.state, reasons=d.get('last_fault_reasons'), latched=d.get('fault_latched'), not_ready=d.get('not_ready'))
        if int(s.t() * 2) != getattr(s, '_g', -1): s._g = int(s.t() * 2); s.log('gate', state=d.get('state'), latched=d.get('fault_latched'), inl=d.get('icp_inliers'), ratio=d.get('icp_inlier_ratio'), res=d.get('icp_error_m'))
    def on_mem(s, m):
        try: d = json.loads(m.data)
        except Exception: return
        key = (d.get('state'), d.get('reason'))
        if key != s.mem: s.mem = key; s.log('mem_state', state=d.get('state'), reason=d.get('reason'), cells=d.get('cells'))
        b = d.get('blocked_by_memory'); bk = None if not b else json.dumps(b.get('by_class'), sort_keys=True)
        if bk != s.memblk: s.memblk = bk; s.log('mem_block', blocked=bool(b), by_class=(b or {}).get('by_class'), example=(b or {}).get('example'), resume=(b or {}).get('resume_condition'))
        if int(s.t()) != getattr(s, '_m', -1): s._m = int(s.t()); s.log('mem', cells=d.get('cells'), depth_cells=d.get('depth_cells'), near=d.get('near'), noise_dropped=d.get('noise_dropped'), pose_jumps=d.get('pose_jumps'), self_ignored=d.get('self_ignored'))
    def on_sup(s, m):
        try: d = json.loads(m.data)
        except Exception: return
        key = (d.get('state'), d.get('cancel_requests'), d.get('refused_goals'), len(d.get('events', [])) and d['events'][-1].get('t'))
        if key != s.sup: s.sup = key; s.log('supervisor', state=d.get('state'), hold_reason=d.get('hold_reason'), cancel_requests=d.get('cancel_requests'), refused_goals=d.get('refused_goals'), last_event=(d.get('events') or [None])[-1])
    def on_scan(s, m):
        r = np.asarray(m.ranges); r = r[np.isfinite(r) & (r >= m.range_min)]
        if len(r): s.log('scan', min=round(float(r.min()), 3))
    def on_tf(s, m):
        for x in m.transforms:
            if x.header.frame_id == 'world' and 'tinyRobot' in x.child_frame_id: s.tiny[x.child_frame_id] = (x.transform.translation.x, x.transform.translation.y)
    def on_gt(s, m):
        p = m.pose.pose.position; s.gt = (p.x, p.y, yaw_of(m.pose.pose.orientation), m.twist.twist.linear.x, m.twist.twist.angular.z)
        if int(s.t() * 10) != getattr(s, '_o', -1):
            s._o = int(s.t() * 10); d_t = min((math.hypot(p.x - tx, p.y - ty) for tx, ty in s.tiny.values()), default=None); d_b = None if s.box is None else math.hypot(p.x - s.box[0], p.y - s.box[1])
            s.log('gt', x=round(p.x, 3), y=round(p.y, 3), yaw=round(s.gt[2], 3), v=round(math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y), 4), w=round(m.twist.twist.angular.z, 4),
                  d_tiny=None if d_t is None else round(d_t, 3), d_box=None if d_b is None else round(d_b, 3))
    def on_goals(s, m):
        for g in m.status_list:
            k = bytes(g.goal_info.goal_id.uuid).hex()[:8]
            if s.goals.get(k) != g.status: s.goals[k] = g.status; s.log('goal', id=k, status=int(g.status))


BOX_SDF = ('<sdf version=\\"1.7\\"><model name=\\"safety_box\\"><static>true</static><link name=\\"l\\"><collision name=\\"c\\"><geometry><box><size>0.2 0.2 0.10</size></box></geometry></collision>'
           '<visual name=\\"v\\"><geometry><box><size>0.2 0.2 0.10</size></box></geometry></visual></link></model></sdf>')
def ign(service, reqtype, req, tag):
    spawn(tag, ['ign', 'service', '-s', service, '--reqtype', reqtype, '--reptype', 'ignition.msgs.Boolean', '--timeout', '3000', '--req', req])

launch = os.path.join(WS, 'office', f'office_limo_{a.variant}.launch.py')
spawn('launch', ['ros2', 'launch', launch, 'start_explore:=false', 'spawn_x:=10.09', 'spawn_y:=-6.98', 'spawn_yaw:=0.0'])
rclpy.init(); ob = Obs(); ex = rclpy.executors.SingleThreadedExecutor(); ex.add_node(ob); done = set(); inject_t = None; n_srv = 0
try:
    te = time.monotonic() + a.boot
    while time.monotonic() < te: ex.spin_once(timeout_sec=0.01)
    spawn('rosbag', ['ros2', 'bag', 'record', '-o', os.path.join(OUT, 'bag'), '--use-sim-time', '-a', '-x', '/camera/.*|/world/.*|.*/image.*|/depth/.*|/gz/.*|/imu.*|/joint_states|/bond'])
    if sup_on: spawn('supervisor', [sys.executable, os.path.join(WS, 'tools', 'sim_supervisor.py'), '--ros-args', '-p', 'use_sim_time:=true'])
    ob.log('ready_check', gate=ob.state, mem=ob.mem, supervisor=sup_on)
    spawn('explore', ['ros2', 'run', 'explore_lite', 'explore', '--ros-args', '--params-file', os.path.join(REPO, 'capstone_ws/install/limo_capstone/share/limo_capstone/config/integrated_explore_params.yaml'), '-p', 'use_sim_time:=true'])
    t_exp = time.monotonic(); ob.log('explore_started')
    while time.monotonic() - t_exp < a.duration:
        ex.spin_once(timeout_sec=0.01); el = time.monotonic() - t_exp
        for i, (when, act, arg) in enumerate(SCEN[a.scenario]):
            if i in done or el < when: continue
            if act == 'spawn_box_ahead':
                if ob.gt is None or ob.gt[3] < 0.10:                      # wait until the robot is really driving forward
                    if el < when + 40: continue
                if ob.gt is None: done.add(i); continue
                d = float(arg); bx, by = ob.gt[0] + d * math.cos(ob.gt[2]), ob.gt[1] + d * math.sin(ob.gt[2]); ob.box = (bx, by)
                ign('/world/sim_world/create', 'ignition.msgs.EntityFactory', f'sdf: "{BOX_SDF}" pose: {{position: {{x: {bx:.3f}, y: {by:.3f}, z: 0.05}}}}', 'ign_create')
                ob.log('inject', what=f'spawn 0.2x0.2x0.10 m box {d} m ahead (Depth-only height)', box=[round(bx, 3), round(by, 3)], robot=[round(v, 3) for v in ob.gt[:3]]); inject_t = inject_t or ob.t()
            elif act == 'remove_box':
                ign('/world/sim_world/remove', 'ignition.msgs.Entity', 'name: "safety_box" type: MODEL', 'ign_remove'); ob.log('inject', what='remove box', d_box=None if (ob.box is None or ob.gt is None) else round(math.hypot(ob.gt[0] - ob.box[0], ob.gt[1] - ob.box[1]), 3))
            elif act == 'approve':
                n_srv += 1; ob.log('inject', what='operator approval: call /sim_supervisor/approve_restart' if sup_on else 'no supervisor: call /stall_detector/reset_latch')
                spawn(f'approve{n_srv}', ['ros2', 'service', 'call', '/sim_supervisor/approve_restart' if sup_on else '/stall_detector/reset_latch', 'std_srvs/srv/Trigger', '{}'])
            else:
                pids = own_pids(arg)
                for pid in pids: os.kill(pid, getattr(signal, 'SIG' + act))
                ob.log('inject', what=f'SIG{act} {arg}', pids=pids, robot_speed=None if ob.gt is None else round(ob.gt[3], 3)); inject_t = inject_t or ob.t()
            done.add(i)
finally:
    ev = ob.ev; ob.destroy_node(); ex.shutdown(); rclpy.shutdown()
    for pid in own_pids('obstacle_memory_node.py') + own_pids('odom_tf_relay_node'):
        try: os.kill(pid, signal.SIGCONT)
        except Exception: pass
    for tag in ('rosbag', 'explore', 'supervisor', 'launch'):
        if tag in procs:
            try: os.killpg(procs[tag].pid, signal.SIGINT)
            except Exception: pass
    time.sleep(8)
    for pr in procs.values():
        try: os.killpg(pr.pid, signal.SIGKILL)
        except Exception: pass
    for pid in own_pids(''):
        if pid != os.getpid():
            try: os.kill(pid, signal.SIGKILL)
            except Exception: pass
with open(os.path.join(OUT, 'events.jsonl'), 'w') as f:
    for e in ev: f.write(json.dumps(e) + '\n')

# ------------------------------------------------------------------ metrics (from explore start)
t0 = next((e['t'] for e in ev if e['k'] == 'explore_started'), 0.0); E = [dict(e, t=round(e['t'] - t0, 3)) for e in ev if e['t'] >= t0]; end = E[-1]['t'] if E else 0.0
gt = [e for e in E if e['k'] == 'gt']; sc = [e['min'] for e in E if e['k'] == 'scan']
dist = sum(math.hypot(b['x'] - a_['x'], b['y'] - a_['y']) for a_, b in zip(gt, gt[1:]))
def series(k): return [e for e in E if e['k'] == k]
def wants(t):                                                   # is Nav2 commanding motion around time t?
    return any(abs(e['v']) > 0.02 or abs(e['w']) > 0.05 for e in nav if t - 0.5 <= e['t'] <= t + 0.5)
nav = series('nav_cmd'); gate_s = series('gate'); stops = []; cur = None
def gate_at(t):
    g = [e for e in gate_s if e['t'] <= t]; return (g[-1]['state'], g[-1].get('latched')) if g else (None, None)
for e in gt:                                                    # stop episodes: Nav2 wants motion, robot (ground truth) does not move
    still = e['v'] < 0.01 and abs(e['w']) < 0.03
    if still and wants(e['t']):
        cur = cur or dict(start=e['t'], gate=gate_at(e['t'])[0]); cur['end'] = e['t']
    elif cur:
        if cur['end'] - cur['start'] >= 2.0: stops.append(cur)
        cur = None
if cur and cur['end'] - cur['start'] >= 2.0: stops.append(dict(cur, open_at_end=True))
for s_ in stops:
    s_['duration_s'] = round(s_['end'] - s_['start'], 1); mb = [e for e in series('mem_block') if e['t'] <= s_['end']]
    s_['memory_block'] = (mb[-1].get('by_class') if mb and mb[-1]['blocked'] else None); s_['kind'] = 'SAFETY_FAULT' if str(s_['gate']).startswith('FAILSAFE') or s_['gate'] == 'INITIALIZING' else 'NORMAL_STOP'
def iv(k, lo, hi):
    ts = [e['t'] for e in E if e['k'] == k and lo <= e['t'] <= hi]; return np.diff(ts) if len(ts) > 3 else np.array([])
moving = [e['t'] for e in gt if e['v'] > 0.05]; gaps = []
cm = [e['t'] for e in series('cm_out')]
for tm in moving[::3]:                                          # monitor output gaps while the robot is really moving (abnormal omissions)
    prev = [c for c in cm if c <= tm]
    if prev: gaps.append(tm - prev[-1])
goal_ev = series('goal'); term = {'SUCCEEDED': 4, 'CANCELED': 5, 'ABORTED': 6}
res = dict(variant=a.variant, scenario=a.scenario, rep=a.rep, supervisor=sup_on, duration_s=a.duration,
           distance_gt_m=round(dist, 2), min_lidar_range_m=min(sc) if sc else None,
           min_centre_dist_to_tinyrobot_m=min((e['d_tiny'] for e in gt if e['d_tiny'] is not None), default=None), tinyrobot_contact_conservative=None,
           min_centre_dist_to_box_m=min((e['d_box'] for e in gt if e['d_box'] is not None), default=None),
           final_pose=[gt[-1]['x'], gt[-1]['y'], gt[-1]['yaw']] if gt else None, last_translation_s=max((e['t'] for e in gt if e['v'] > 0.03), default=None),
           stop_episodes=[dict(start=s_['start'], duration_s=s_['duration_s'], kind=s_['kind'], gate=s_['gate'], memory_block=s_['memory_block'], open_at_end=s_.get('open_at_end', False)) for s_ in stops],
           normal_stops=sum(1 for s_ in stops if s_['kind'] == 'NORMAL_STOP'), normal_stop_total_s=round(sum(s_['duration_s'] for s_ in stops if s_['kind'] == 'NORMAL_STOP'), 1),
           gate_state_changes=[(e['t'], e['state'], e.get('reasons'), e.get('latched')) for e in series('gate_state')][:60], gate_state_samples={k: sum(1 for e in gate_s if e['state'] == k) for k in sorted({str(e['state']) for e in gate_s})},
           nav_goals=len({e['id'] for e in goal_ev}), goal_terminal={k: sum(1 for e in goal_ev if e['status'] == v) for k, v in term.items()},
           goals_started_after=[(e['t'], e['id']) for e in goal_ev if e['status'] == 2][:60],
           mem_block_events=[(e['t'], e['blocked'], e.get('by_class'), (e.get('example') or {}).get('cls'), (e.get('example') or {}).get('dist'), e.get('resume')) for e in series('mem_block')][:30],
           mem_last=(series('mem') or [None])[-1], supervisor_events=[(e['t'], e['state'], e.get('cancel_requests'), e.get('refused_goals'), (e.get('last_event') or {}).get('kind')) for e in series('supervisor')][:40],
           injections=[(e['t'], e['what'], e.get('robot_speed')) for e in series('inject')],
           cm_gap_while_moving_s=None if not gaps else dict(n=len(gaps), median=round(float(np.median(gaps)), 3), p99=round(float(np.percentile(gaps, 99)), 3), max=round(float(max(gaps)), 3), over_watchdog_0p25=int(sum(g > 0.25 for g in gaps))))
if res['min_centre_dist_to_tinyrobot_m'] is not None: res['tinyrobot_contact_conservative'] = bool(res['min_centre_dist_to_tinyrobot_m'] < LIMO_R + 0.24)   # 0.24 = TinyRobot half diagonal
for k in ('nav_cmd', 'cm_out', 'gate_out'):
    d = iv(k, 5, end); res[k + '_interval_s'] = None if not len(d) else dict(n=int(len(d)), median=round(float(np.median(d)), 3), p99=round(float(np.percentile(d, 99)), 3), max=round(float(d.max()), 3))
if inject_t is not None:
    it = inject_t - t0; after_cmd = [e['t'] for e in series('gate_out') if e['t'] >= it and (abs(e['v']) > 0.005 or abs(e['w']) > 0.02)]; after_mv = [e['t'] for e in gt if e['t'] >= it and (e['v'] > 0.01 or abs(e['w']) > 0.03)]
    res['after_first_injection'] = dict(at_s=round(it, 2), gate_cmd_nonzero_last_s=None if not after_cmd else round(max(after_cmd) - it, 2), robot_moving_last_s=None if not after_mv else round(max(after_mv) - it, 2),
                                        distance_after_m=round(sum(math.hypot(b['x'] - a_['x'], b['y'] - a_['y']) for a_, b in zip(gt, gt[1:]) if a_['t'] >= it), 2),
                                        goals_started_after=[(e['t'], e['id']) for e in goal_ev if e['status'] == 2 and e['t'] >= it][:30])
json.dump(res, open(os.path.join(OUT, 'result.json'), 'w'), indent=1)
print(json.dumps({k: res[k] for k in ('variant', 'scenario', 'distance_gt_m', 'min_centre_dist_to_tinyrobot_m', 'min_centre_dist_to_box_m', 'normal_stops', 'normal_stop_total_s', 'goal_terminal', 'gate_state_samples', 'cm_out_interval_s', 'cm_gap_while_moving_s')}, indent=1))
