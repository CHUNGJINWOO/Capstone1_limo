#!/usr/bin/env python3
"""Office + LIMO Gazebo follow-up tests (headless): controlled goals, spawned obstacles with known geometry, fault injection WHILE THE ROBOT IS MOVING.
Start through run_office2.sh. tools/run_office.py (exploration batch of 2026-11-14) is kept unchanged.
All distances to obstacles are computed from Gazebo GROUND TRUTH poses and the body rectangle (0.322 x 0.22 m). A value <= 0 is a GEOMETRIC overlap;
physical contact forces are not measured (no contact sensor) and stay UNVERIFIED.
Outputs: runs/<run_id>/office_<variant>/<scenario>_rep<N>/{bag, events.jsonl, gt.csv, result.json, meta.json, logs/}."""
import argparse, hashlib, json, math, os, signal, subprocess, sys, time
SPAWN = (10.09, -6.98, 0.0)                     # world pose of the LIMO at start (= map/odom origin, yaw 0)
BODY = (-0.163, 0.161, -0.11, 0.11)
def wall(name, x0, x1, y): return dict(type='box', name=name, x=(x0 + x1) / 2, y=y, sx=abs(x1 - x0), sy=0.04, sz=0.5)
def pole(name, x, y, h=0.45): return dict(type='cyl', name=name, x=x, y=y, r=0.0125, h=h)
GOAL = (3.2, 0.0)
SCEN = {
    'explore': dict(mode='explore', duration=150),
    'straight': dict(mode='goal', goal=GOAL, duration=60),
    'corridor_0p80': dict(mode='goal', goal=GOAL, duration=70, objects=[wall('wall_l', 0.8, 2.6, 0.42), wall('wall_r', 0.8, 2.6, -0.42)]),       # inner faces at +-0.40 m
    'chair_legs': dict(mode='goal', goal=GOAL, duration=80, objects=[pole('leg1', 1.6, 0.2), pole('leg2', 1.6, -0.2), pole('leg3', 2.0, 0.2), pole('leg4', 2.0, -0.2)]),
    'low_box_static': dict(mode='goal', goal=GOAL, duration=80, objects=[dict(type='box', name='lowbox', x=1.6, y=0.0, sx=0.2, sy=0.2, sz=0.10)]),
    'spin_free': dict(mode='spin', duration=45, objects=[pole('pole', 0.0, 0.30)]),          # 0.105 m outside the body corner circle (0.195), outside the padded corner (0.236)
    'spin_tight': dict(mode='spin', duration=45, objects=[pole('pole', 0.0, 0.21)]),         # 0.015 m outside the body corner circle, INSIDE the padded corner sweep
    'tf_jitter': dict(mode='goal', goal=GOAL, duration=70, fault=('JITTER', 'odom_tf_relay_node'), after=[]),
    # fault while moving; `after` times are seconds after the injection
    'mv_memory_kill': dict(mode='goal', goal=GOAL, duration=90, fault=('KILL', 'obstacle_memory_node.py'), after=[(15, 'approve'), (20, 'goal')]),
    'mv_memory_stop': dict(mode='goal', goal=GOAL, duration=90, fault=('STOP', 'obstacle_memory_node.py'), after=[(5, 'CONT'), (15, 'approve'), (20, 'goal')]),
    'mv_odom_tf_stop': dict(mode='goal', goal=GOAL, duration=90, fault=('STOP', 'odom_tf_relay_node'), after=[(5, 'CONT'), (15, 'approve'), (20, 'goal')]),
    'mv_depth_delay': dict(mode='goal', goal=GOAL, duration=90, fault=('STOP', 'depth_to_pointcloud_fixed_node'), after=[(1.5, 'CONT'), (15, 'approve'), (20, 'goal')]),
}
ap = argparse.ArgumentParser(); ap.add_argument('--variant', required=True); ap.add_argument('--run-id', required=True); ap.add_argument('--scenario', required=True, choices=sorted(SCEN))
ap.add_argument('--domain', default='184'); ap.add_argument('--boot', type=float, default=55.0); ap.add_argument('--rep', default='1'); ap.add_argument('--supervisor', choices=['on', 'off'], default=None)
a = ap.parse_args(); SC = SCEN[a.scenario]; sup_on = (a.supervisor == 'on') if a.supervisor else (a.variant in ('fixed2', 'fixed3'))
os.environ.update(ROS_DOMAIN_ID=a.domain, ROS_LOCALHOST_ONLY='1', PYTHONDONTWRITEBYTECODE='1', PYTHONNOUSERSITE='1', IGN_PARTITION=f'safety_{a.domain}_{os.getpid()}')
import numpy as np, rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose, Spin
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import String
WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); REPO = os.path.dirname(os.path.dirname(WS))
OUT = os.path.join(WS, 'runs', a.run_id, f'office_{a.variant}', f'{a.scenario}_rep{a.rep}')
if os.path.exists(OUT): sys.exit(f'{OUT} exists, refusing to overwrite')
os.makedirs(os.path.join(OUT, 'logs')); procs = {}


def spawn(tag, cmd):
    procs[tag] = subprocess.Popen(cmd, stdout=open(os.path.join(OUT, 'logs', tag + '.log'), 'w'), stderr=subprocess.STDOUT, start_new_session=True, stdin=subprocess.DEVNULL)


def own_pids(needle):
    out = []
    for pid in filter(str.isdigit, os.listdir('/proc')):
        try:
            if needle not in open(f'/proc/{pid}/cmdline', 'rb').read().decode(errors='ignore').replace('\0', ' '): continue
            if f'IGN_PARTITION={os.environ["IGN_PARTITION"]}' in open(f'/proc/{pid}/environ', 'rb').read().decode(errors='ignore'): out.append(int(pid))
        except Exception: pass
    return out


def sig(needle, name):
    pids = own_pids(needle)
    for pid in pids:
        try: os.kill(pid, getattr(signal, 'SIG' + name))
        except Exception: pass
    return pids


def yaw_of(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
def sha(path): return hashlib.sha256(open(path, 'rb').read()).hexdigest()[:16]


def body_gap(pose, o):
    """ground-truth distance between the body rectangle and an obstacle surface (<= 0: geometric overlap)"""
    x, y, yaw = pose; c, s = math.cos(yaw), math.sin(yaw); ox, oy = SPAWN[0] + o['x'], SPAWN[1] + o['y']
    edge = [(bx, by) for bx in np.linspace(BODY[0], BODY[1], 17) for by in (BODY[2], BODY[3])] + [(bx, by) for by in np.linspace(BODY[2], BODY[3], 9) for bx in (BODY[0], BODY[1])]
    best = 9.9
    for bx, by in edge:
        px, py = x + bx * c - by * s, y + bx * s + by * c
        if o['type'] == 'cyl': d = math.hypot(px - ox, py - oy) - o['r']
        else:
            dx, dy = abs(px - ox) - o['sx'] / 2, abs(py - oy) - o['sy'] / 2
            d = math.hypot(max(dx, 0), max(dy, 0)) + min(max(dx, dy), 0.0)
        best = min(best, d)
    lx, ly = (ox - x) * c + (oy - y) * s, -(ox - x) * s + (oy - y) * c            # obstacle centre inside the body
    if BODY[0] <= lx <= BODY[1] and BODY[2] <= ly <= BODY[3]: best = min(best, -0.01)
    return best


class Obs(Node):
    def __init__(s):
        super().__init__('safety_office_observer2'); s.ev = []; s.t0 = time.monotonic(); s.state = None; s.goals = {}; s.gt = None; s.gtlog = []; s.mem = None; s.sup = None; s.memblk = None; s.path = 0.0; s.gaps = {}
        S = s.create_subscription
        S(String, '/stall_detector/status_json', s.on_gate, 20); S(String, '/collision_monitor/memory_status', s.on_mem, 10); S(String, '/sim_supervisor/status', s.on_sup, 10)
        for topic, key in (('/cmd_vel', 'gate_out'), ('/cmd_vel_raw', 'cm_out'), ('/cmd_vel_pre_cm', 'nav_cmd')):
            S(Twist, topic, (lambda k: lambda m: s.log(k, v=round(m.linear.x, 4), w=round(m.angular.z, 4)))(key), 50)
        S(Odometry, '/ground_truth/world_odom', s.on_gt, 100)
        S(GoalStatusArray, '/navigate_to_pose/_action/status', s.on_goals, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        s.nav = ActionClient(s, NavigateToPose, 'navigate_to_pose'); s.spin_cli = ActionClient(s, Spin, 'spin')
    def t(s): return round(time.monotonic() - s.t0, 4)
    def log(s, k, **kw): s.ev.append(dict(t=s.t(), k=k, **kw))
    def on_gate(s, m):
        try: d = json.loads(m.data)
        except Exception: return
        if d.get('state') != s.state:
            s.state = d.get('state'); s.log('gate_state', state=s.state, reasons=d.get('last_fault_reasons'), latched=d.get('fault_latched'), not_ready=d.get('not_ready'))
    def on_mem(s, m):
        try: d = json.loads(m.data)
        except Exception: return
        key = (d.get('state'), d.get('reason'))
        if key != s.mem: s.mem = key; s.log('mem_state', state=d.get('state'), reason=d.get('reason'), cells=d.get('cells'))
        b = d.get('blocked_by_memory'); bk = None if not b else json.dumps(b.get('by_class'), sort_keys=True)
        if bk != s.memblk: s.memblk = bk; s.log('mem_block', blocked=bool(b), by_class=(b or {}).get('by_class'), example=(b or {}).get('example'), resume=(b or {}).get('resume_condition'))
    def on_sup(s, m):
        try: d = json.loads(m.data)
        except Exception: return
        key = (d.get('state'), d.get('cancel_requests'), d.get('refused_goals'), len(d.get('events', [])) and d['events'][-1].get('t'))
        if key != s.sup: s.sup = key; s.log('supervisor', state=d.get('state'), cancel_requests=d.get('cancel_requests'), refused_goals=d.get('refused_goals'), last_event=(d.get('events') or [None])[-1])
    def on_gt(s, m):
        p = m.pose.pose.position; v = math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y); g = (p.x, p.y, yaw_of(m.pose.pose.orientation), v, m.twist.twist.angular.z)
        if s.gt is not None: s.path += math.hypot(g[0] - s.gt[0], g[1] - s.gt[1])
        s.gt = g; row = [s.t(), round(g[0], 4), round(g[1], 4), round(g[2], 4), round(v, 4), round(g[4], 4), round(s.path, 4)]
        for o in SC.get('objects', []):
            d = body_gap(g[:3], o); row.append(round(d, 4))
            if d < s.gaps.get(o['name'], 9.9): s.gaps[o['name']] = d
        s.gtlog.append(row)
    def on_goals(s, m):
        for g in m.status_list:
            k = bytes(g.goal_info.goal_id.uuid).hex()[:8]
            if s.goals.get(k) != g.status: s.goals[k] = g.status; s.log('goal', id=k, status=int(g.status))
    def send_goal(s, xy, tag):
        g = NavigateToPose.Goal(); g.pose.header.frame_id = 'map'; g.pose.header.stamp = s.get_clock().now().to_msg(); g.pose.pose.position.x, g.pose.pose.position.y = float(xy[0]), float(xy[1]); g.pose.pose.orientation.w = 1.0
        ok = s.nav.wait_for_server(timeout_sec=5.0); s.log('send_goal', tag=tag, goal=list(xy), server=ok)
        if ok: s.nav.send_goal_async(g)
    def send_spin(s, yaw):
        g = Spin.Goal(); g.target_yaw = float(yaw); ok = s.spin_cli.wait_for_server(timeout_sec=5.0); s.log('send_spin', target_yaw=yaw, server=ok)
        if ok: s.spin_cli.send_goal_async(g)


def sdf(o):
    geo = f'<box><size>{o["sx"]} {o["sy"]} {o["sz"]}</size></box>' if o['type'] == 'box' else f'<cylinder><radius>{o["r"]}</radius><length>{o["h"]}</length></cylinder>'
    return (f'<sdf version=\\"1.7\\"><model name=\\"{o["name"]}\\"><static>true</static><link name=\\"l\\"><collision name=\\"c\\"><geometry>{geo}</geometry></collision>'
            f'<visual name=\\"v\\"><geometry>{geo}</geometry></visual></link></model></sdf>')


launch = os.path.join(WS, 'office', f'office_limo_{a.variant}.launch.py'); V = os.path.join(WS, a.variant)
files = [os.path.join(d, f) for sub in ((a.variant,) + (('fixed2',) if a.variant == 'fixed3' else ())) for d, _, fs in os.walk(os.path.join(WS, sub)) for f in fs if f.endswith(('.py', '.yaml', '.xml'))] + [launch, os.path.abspath(__file__), os.path.join(WS, 'tools', 'sim_supervisor.py')] + \
        [os.path.join(WS, 'office', f) for f in os.listdir(os.path.join(WS, 'office')) if a.variant in f and f.endswith('.yaml')]
json.dump(dict(run_id=a.run_id, variant=a.variant, scenario=a.scenario, rep=a.rep, supervisor=sup_on, started=time.strftime('%Y-%m-%dT%H:%M:%S%z'), spawn_world_xyyaw=SPAWN, scenario_def={k: v for k, v in SC.items()},
               random_seed='not controllable: Gazebo physics/sensor noise and DDS timing are not seeded by this launch; repeats differ', domain=a.domain, boot_s=a.boot,
               code_sha256_16={os.path.relpath(f, WS): sha(f) for f in sorted(files)}), open(os.path.join(OUT, 'meta.json'), 'w'), indent=1, default=str)
spawn('launch', ['ros2', 'launch', launch, 'start_explore:=false', f'spawn_x:={SPAWN[0]}', f'spawn_y:={SPAWN[1]}', 'spawn_yaw:=0.0'])
rclpy.init(); ob = Obs(); ex = rclpy.executors.SingleThreadedExecutor(); ex.add_node(ob); inject_t = None; pending = []; jitter_until = None; jit_state = None; note = None
try:
    te = time.monotonic() + a.boot - 12
    while time.monotonic() < te: ex.spin_once(timeout_sec=0.005)
    for i, o in enumerate(SC.get('objects', [])):                 # obstacles are created before the task starts (static scene)
        z = (o['sz'] if o['type'] == 'box' else o['h']) / 2
        spawn(f'ign_create_{i}', ['ign', 'service', '-s', '/world/sim_world/create', '--reqtype', 'ignition.msgs.EntityFactory', '--reptype', 'ignition.msgs.Boolean', '--timeout', '3000', '--req',
                                  f'sdf: "{sdf(o)}" pose: {{position: {{x: {SPAWN[0] + o["x"]:.3f}, y: {SPAWN[1] + o["y"]:.3f}, z: {z:.3f}}}}}'])
    te = time.monotonic() + 12
    while time.monotonic() < te: ex.spin_once(timeout_sec=0.005)
    spawn('rosbag', ['ros2', 'bag', 'record', '-o', os.path.join(OUT, 'bag'), '--use-sim-time', '-a', '-x', '/camera/.*|/world/.*|.*/image.*|/depth/.*|/gz/.*|/imu.*|/joint_states|/bond'])
    if sup_on: spawn('supervisor', [sys.executable, os.path.join(WS, 'tools', 'sim_supervisor.py'), '--ros-args', '-p', 'use_sim_time:=true'])
    te = time.monotonic() + 3
    while time.monotonic() < te: ex.spin_once(timeout_sec=0.005)
    cli = ob.spin_cli if SC['mode'] == 'spin' else ob.nav; te = time.monotonic() + 45          # 2026-11-15: wait for the Nav2 action server (run mv_memory_stop_rep1 sent its goal before bt_navigator was up and never moved)
    while SC['mode'] != 'explore' and not cli.server_is_ready() and time.monotonic() < te: ex.spin_once(timeout_sec=0.01)
    ob.log('ready_check', gate=ob.state, mem=ob.mem, supervisor=sup_on, gt=None if ob.gt is None else [round(v, 3) for v in ob.gt[:3]]); t_task = time.monotonic(); path0 = ob.path
    if SC['mode'] == 'explore':
        spawn('explore', ['ros2', 'run', 'explore_lite', 'explore', '--ros-args', '--params-file', os.path.join(REPO, 'capstone_ws/install/limo_capstone/share/limo_capstone/config/integrated_explore_params.yaml'), '-p', 'use_sim_time:=true'])
    elif SC['mode'] == 'goal': ob.send_goal(SC['goal'], 'first')
    else: ob.send_spin(3.14)
    ob.log('task_started')
    while time.monotonic() - t_task < SC['duration']:
        ex.spin_once(timeout_sec=0.003); now = time.monotonic()
        if 'fault' in SC and inject_t is None:
            moving = ob.gt is not None and ob.gt[3] > 0.20 and ob.path - path0 > 0.8          # really translating, after 0.8 m of travel
            if moving:
                act, needle = SC['fault']; v_now = ob.gt[3]
                if act == 'JITTER': jitter_until = now + 15.0; jit_state = ('CONT', now); pids = own_pids(needle)
                else: pids = sig(needle, act)
                inject_t = now; ob.log('inject', what=f'SIG{act} {needle}', pids=pids, gt_speed=round(v_now, 3), gt_path=round(ob.path, 4)); pending = [(inject_t + dt, what) for dt, what in SC.get('after', [])]
            elif now - t_task > 40 and note is None:
                note = 'INJECTION_NOT_PERFORMED: the robot never drove faster than 0.20 m/s after 0.8 m of travel'; ob.log('inject_failed', why=note)
        if jitter_until is not None:
            st, since = jit_state
            if now > jitter_until: sig(SC['fault'][1], 'CONT'); jitter_until = None; ob.log('inject', what='jitter end')
            elif st == 'CONT' and now - since > 0.35: sig(SC['fault'][1], 'STOP'); jit_state = ('STOP', now)
            elif st == 'STOP' and now - since > 0.15: sig(SC['fault'][1], 'CONT'); jit_state = ('CONT', now)
        for item in list(pending):
            if now >= item[0]:
                pending.remove(item); what = item[1]
                if what == 'CONT': pids = sig(SC['fault'][1], 'CONT'); ob.log('inject', what=f'SIGCONT {SC["fault"][1]}', pids=pids)
                elif what == 'approve':
                    ob.log('inject', what='operator approval: /sim_supervisor/approve_restart' if sup_on else 'no supervisor: /stall_detector/reset_latch')
                    spawn('approve', ['ros2', 'service', 'call', '/sim_supervisor/approve_restart' if sup_on else '/stall_detector/reset_latch', 'std_srvs/srv/Trigger', '{}'])
                elif what == 'goal': ob.send_goal(SC['goal'], 'new_after_approval')
finally:
    ev = ob.ev; gtlog = ob.gtlog; gaps = dict(ob.gaps); ob.destroy_node(); ex.shutdown(); rclpy.shutdown()
    for needle in ('obstacle_memory_node.py', 'odom_tf_relay_node', 'depth_to_pointcloud_fixed_node'): sig(needle, 'CONT')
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
with open(os.path.join(OUT, 'gt.csv'), 'w') as f:
    f.write('t,x,y,yaw,v,w,path' + ''.join(',gap_' + o['name'] for o in SC.get('objects', [])) + '\n')
    for r in gtlog: f.write(','.join(map(str, r)) + '\n')

# ------------------------------------------------------------------ metrics
t0 = next((e['t'] for e in ev if e['k'] == 'task_started'), 0.0); E = [dict(e, t=round(e['t'] - t0, 4)) for e in ev if e['t'] >= t0 - 0.001]
G = np.array([r[:7] for r in gtlog if r[0] >= t0]) if gtlog else np.zeros((0, 7)); G[:, 0] -= t0 if len(G) else 0
def series(k): return [e for e in E if e['k'] == k]
nav = series('nav_cmd'); cm = [e['t'] for e in series('cm_out')]; gs = series('gate_state')
def gate_at(t):
    g = [e for e in ev if e['k'] == 'gate_state' and e['t'] - t0 <= t]; return g[-1]['state'] if g else None
want_t = np.array([e['t'] for e in nav if abs(e['v']) > 0.02 or abs(e['w']) > 0.05])
def wants(t): return bool(len(want_t)) and bool(np.any(np.abs(want_t - t) <= 0.5))
stops = []; cur = None
for r in G[::5]:
    still = r[4] < 0.01 and abs(r[5]) < 0.03
    if still and wants(r[0]): cur = cur or dict(start=round(float(r[0]), 2), gate=gate_at(r[0])); cur['end'] = round(float(r[0]), 2)
    elif cur:
        if cur['end'] - cur['start'] >= 2.0: stops.append(cur)
        cur = None
if cur and cur['end'] - cur['start'] >= 2.0: stops.append(dict(cur, open_at_end=True))
for s_ in stops:
    s_['duration_s'] = round(s_['end'] - s_['start'], 1); mb = [e for e in series('mem_block') if e['t'] <= s_['end']]
    blk = mb[-1] if mb and mb[-1]['blocked'] else None
    s_['cause'] = 'SAFETY_FAULT (Gate ' + str(s_['gate']) + ')' if str(s_['gate']).startswith('FAILSAFE') or s_['gate'] == 'INITIALIZING' else ('NORMAL_STOP blocked_by_memory ' + json.dumps(blk.get('by_class')) if blk else 'NORMAL_STOP (monitor / no memory block reported)')
gaps_mv = []
for r in G[::10]:
    if r[4] > 0.05:
        prev = [c for c in cm if c <= r[0]]
        if prev: gaps_mv.append(float(r[0] - prev[-1]))
goal_ev = series('goal'); name = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}
final = None if not len(G) else [round(float(v), 3) for v in G[-1, 1:4]]
res = dict(variant=a.variant, scenario=a.scenario, rep=a.rep, supervisor=sup_on, note=note, distance_gt_m=round(float(G[-1, 6] - G[0, 6]), 3) if len(G) else None, final_pose_world=final,
           final_dist_to_goal_m=None if (final is None or 'goal' not in SC) else round(math.hypot(final[0] - SPAWN[0] - SC['goal'][0], final[1] - SPAWN[1] - SC['goal'][1]), 3),
           yaw_travel_rad=round(float(np.sum(np.abs((np.diff(G[:, 3]) + math.pi) % (2 * math.pi) - math.pi))), 2) if len(G) > 1 else None,
           goal_events=[(e['t'], e['id'], name.get(e['status'], e['status'])) for e in goal_ev][:40], goal_terminal={v: sum(1 for e in goal_ev if e['status'] == k) for k, v in name.items()},
           time_to_first_success_s=next((e['t'] for e in goal_ev if e['status'] == 4), None),
           min_body_gap_gt_m={k: round(v, 4) for k, v in gaps.items()}, geometric_overlap=any(v <= 0 for v in gaps.values()) if gaps else None, physical_contact='UNVERIFIED (no contact sensor in this test)',
           stop_episodes=[dict(start=s_['start'], duration_s=s_['duration_s'], cause=s_['cause'], open_at_end=s_.get('open_at_end', False)) for s_ in stops],
           gate_state_changes=[(e['t'], e['state'], e.get('reasons'), e.get('latched')) for e in gs][:40],
           mem_block_events=[(e['t'], e['blocked'], e.get('by_class'), (e.get('example') or {}).get('cls'), (e.get('example') or {}).get('dist'), (e.get('example') or {}).get('travel_since_hit_m'), e.get('resume')) for e in series('mem_block')][:30],
           supervisor_events=[(e['t'], e['state'], e.get('cancel_requests'), e.get('refused_goals'), (e.get('last_event') or {}).get('kind')) for e in series('supervisor')][:40],
           injections=[(e['t'], e['what'], e.get('gt_speed')) for e in series('inject')],
           cm_gap_while_moving_s=None if not gaps_mv else dict(n=len(gaps_mv), median=round(float(np.median(gaps_mv)), 3), p99=round(float(np.percentile(gaps_mv, 99)), 3), max=round(max(gaps_mv), 3), over_watchdog_0p25=int(sum(g > 0.25 for g in gaps_mv))))
inj = [e for e in series('inject') if e.get('gt_speed') is not None]
if inj and len(G):
    ti = inj[0]['t']; after = G[G[:, 0] >= ti]; fs = next((e for e in gs if e['t'] >= ti and str(e['state']).startswith('FAILSAFE')), None)
    nz = [e['t'] for e in series('gate_out') if e['t'] >= ti and (abs(e['v']) > 0.005 or abs(e['w']) > 0.02)]
    first_zero = next((e['t'] for e in series('gate_out') if e['t'] >= ti and abs(e['v']) <= 0.005 and abs(e['w']) <= 0.02), None)
    rest_i = next((i for i in range(len(after)) if np.all(after[i:i + 25, 4] < 0.005) and np.all(np.abs(after[i:i + 25, 5]) < 0.02)), None)       # 0.5 s at rest
    ap_t = next((e['t'] for e in series('inject') if 'approv' in e['what'] or 'reset_latch' in e['what']), None); ng_t = next((e['t'] for e in series('send_goal') if e['tag'] != 'first'), None)
    def path_between(t1, t2):
        seg = G[(G[:, 0] >= t1) & (G[:, 0] <= t2)]; return None if len(seg) < 2 else round(float(seg[-1, 6] - seg[0, 6]), 4)
    cancel = next((e for e in goal_ev if e['t'] >= ti and e['status'] in (3, 5, 6)), None)
    res['fault_while_moving'] = dict(
        injected_at_s=round(ti, 3), gt_speed_at_injection_mps=inj[0]['gt_speed'], valid_moving_injection=bool(inj[0]['gt_speed'] > 0.10),
        gate_fault_detect_s=None if fs is None else round(fs['t'] - ti, 3), gate_fault_reasons=None if fs is None else fs.get('reasons'),
        first_zero_command_s=None if first_zero is None else round(first_zero - ti, 3),
        robot_at_rest_s=None if rest_i is None else round(float(after[rest_i, 0] - ti), 3), gt_extra_distance_m=None if rest_i is None else round(float(after[rest_i, 6] - after[0, 6]), 4),
        goal_cancel_s=None if cancel is None else round(cancel['t'] - ti, 3), goal_cancel_status=None if cancel is None else {3: 'CANCELING', 5: 'CANCELED', 6: 'ABORTED'}[cancel['status']],
        gt_distance_rest_to_approval_m=None if (rest_i is None or ap_t is None) else path_between(float(after[rest_i, 0]), ap_t),
        gt_distance_approval_to_new_goal_m=None if (ap_t is None or ng_t is None) else path_between(ap_t, ng_t), gt_distance_after_new_goal_m=None if ng_t is None else path_between(ng_t, 1e9),
        new_goals_started_before_approval=[(e['t'], e['id']) for e in goal_ev if e['status'] == 2 and ti < e['t'] < (ap_t or 1e9)])
elif 'fault' in SC:
    res['fault_while_moving'] = dict(valid_moving_injection=False, note=note or 'no injection event')
json.dump(res, open(os.path.join(OUT, 'result.json'), 'w'), indent=1)
print(json.dumps({k: res.get(k) for k in ('variant', 'scenario', 'rep', 'note', 'distance_gt_m', 'final_dist_to_goal_m', 'goal_terminal', 'time_to_first_success_s', 'min_body_gap_gt_m', 'geometric_overlap', 'stop_episodes', 'fault_while_moving', 'cm_gap_while_moving_s')}, indent=1))
