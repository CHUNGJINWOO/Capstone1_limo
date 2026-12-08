#!/usr/bin/env python3
"""nav2_coldstart_probe.py - cold-start evidence (E-L / E-S) against REAL Humble Nav2 binaries in an isolated graph (ROS_LOCALHOST_ONLY=1, own domain).
No robot, no simulator: static TF (map->odom->base_link identity), a dummy all-free costmap, every velocity output remapped to /probe/cmd_vel_*.
Servers: controller_server (follow_path, RPP), behavior_server (spin, wait), bt_navigator (navigate_to_pose; BT = a single Wait node -> wait on behavior_server).
A prototype OBSERVER (the proposed Gate rule, not the Gate) evaluates per action: IDLE_PROVEN_EL (ACTIVE transition seen after it subscribed, the status writer
already present before that transition, writer GID unchanged since, node ACTIVE now, no active goal in samples since) / IDLE_PROVEN_ES (latest sample from the
same single writer since, no active goal) / BLOCKED_ACTIVE_GOALS / UNOBSERVED:<why>. ACTIVE alone is never enough.
mode 'phases': A first start (direct change_state) incl. goals while INACTIVE; B..C each motion server deactivated while its goal runs (velocity output and terminal
status measured); D late observer + goal it did not see start; E behavior_server SIGKILL + restart (GID change).
mode 'manager': lifecycle_manager (autostart) + three running goals, then PAUSE and RESUME through /lifecycle_manager_navigation/manage_nodes.
usage: source /opt/ros/humble/setup.bash; ROS_DOMAIN_ID=<free> ROS_LOCALHOST_ONLY=1 PYTHONNOUSERSITE=1 python3 tools/nav2_coldstart_probe.py <phases|manager> <out_dir>"""
import json, math, os, signal, subprocess, sys, time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from action_msgs.msg import GoalStatusArray
from lifecycle_msgs.msg import TransitionEvent, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.action import Spin, FollowPath, NavigateToPose
from nav2_msgs.msg import Costmap
from nav2_msgs.srv import ManageLifecycleNodes
from geometry_msgs.msg import Twist, PolygonStamped, Point32, PoseStamped, TransformStamped
from nav_msgs.msg import Path
from builtin_interfaces.msg import Duration
from tf2_ros import StaticTransformBroadcaster

ST = {0: 'UNKNOWN', 1: 'ACCEPTED', 2: 'EXECUTING', 3: 'CANCELING', 4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}
ACTIVE_ST = ('ACCEPTED', 'EXECUTING', 'CANCELING')
BT = '<root main_tree_to_execute="MainTree"><BehaviorTree ID="MainTree"><Wait wait_duration="25"/></BehaviorTree></root>\n'
ACTIONS = {'follow_path': 'controller_server', 'spin': 'behavior_server', 'wait': 'behavior_server', 'navigate_to_pose': 'bt_navigator'}


def params(out):
    bt = os.path.join(out, 'wait_only.xml'); open(bt, 'w').write(BT)
    p = {
        'controller_server': """controller_server:
  ros__parameters:
    controller_frequency: 10.0
    min_x_velocity_threshold: 0.001
    min_y_velocity_threshold: 0.5
    min_theta_velocity_threshold: 0.001
    progress_checker_plugin: "progress_checker"
    goal_checker_plugins: ["goal_checker"]
    controller_plugins: ["FollowPath"]
    progress_checker:
      plugin: "nav2_controller::SimpleProgressChecker"
      required_movement_radius: 0.5
      movement_time_allowance: 120.0
    goal_checker:
      plugin: "nav2_controller::SimpleGoalChecker"
      xy_goal_tolerance: 0.25
      yaw_goal_tolerance: 0.25
      stateful: True
    FollowPath:
      plugin: "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
      desired_linear_vel: 0.15
local_costmap:
  local_costmap:
    ros__parameters:
      global_frame: odom
      robot_base_frame: base_link
      rolling_window: true
      width: 3
      height: 3
      resolution: 0.05
      plugins: ["inflation_layer"]
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
""",
        'behavior_server': """behavior_server:
  ros__parameters:
    costmap_topic: local_costmap/costmap_raw
    footprint_topic: local_costmap/published_footprint
    cycle_frequency: 10.0
    behavior_plugins: ["spin", "wait"]
    spin:
      plugin: "nav2_behaviors/Spin"
    wait:
      plugin: "nav2_behaviors/Wait"
    global_frame: odom
    robot_base_frame: base_link
    transform_tolerance: 0.1
    simulate_ahead_time: 2.0
    max_rotational_vel: 0.5
    min_rotational_vel: 0.2
    rotational_acc_lim: 3.2
""",
        'bt_navigator': f"""bt_navigator:
  ros__parameters:
    global_frame: map
    robot_base_frame: base_link
    odom_topic: odom
    default_nav_to_pose_bt_xml: {bt}
    default_nav_through_poses_bt_xml: {bt}
    plugin_lib_names: ["nav2_wait_action_bt_node"]
"""}
    files = {}
    for k, v in p.items():
        files[k] = os.path.join(out, k + '.yaml'); open(files[k], 'w').write(v)
    return files


EXE = {'controller_server': '/opt/ros/humble/lib/nav2_controller/controller_server', 'behavior_server': '/opt/ros/humble/lib/nav2_behaviors/behavior_server',
       'bt_navigator': '/opt/ros/humble/lib/nav2_bt_navigator/bt_navigator'}
REMAP = {'controller_server': ['-r', 'cmd_vel:=/probe/cmd_vel_controller'], 'behavior_server': ['-r', 'cmd_vel:=/probe/cmd_vel_behavior'], 'bt_navigator': []}


class Probe(Node):
    def __init__(s, out):
        super().__init__('nav2_coldstart_probe'); s.out = out; s.t0 = time.monotonic(); s.ev = []; s.cmd = {'controller': [], 'behavior': []}; s.observers = {}
        s.tfb = StaticTransformBroadcaster(s); tfs = []
        for parent, child in (('map', 'odom'), ('odom', 'base_link')):
            t = TransformStamped(); t.header.frame_id = parent; t.child_frame_id = child; t.transform.rotation.w = 1.0; tfs.append(t)
        s.tfb.sendTransform(tfs)
        s.p_cost = s.create_publisher(Costmap, '/local_costmap/costmap_raw', 10); s.p_fp = s.create_publisher(PolygonStamped, '/local_costmap/published_footprint', 10)
        s.create_timer(0.5, s.pub_costmap)
        for k in ('controller', 'behavior'):
            s.create_subscription(Twist, f'/probe/cmd_vel_{k}', lambda m, k=k: s.cmd[k].append((s.now(), m.linear.x, m.angular.z)), 50)
        s.cs = {n: s.create_client(ChangeState, f'/{n}/change_state') for n in EXE}; s.gs = {n: s.create_client(GetState, f'/{n}/get_state') for n in EXE}
        s.ac = {'spin': ActionClient(s, Spin, 'spin'), 'follow_path': ActionClient(s, FollowPath, 'follow_path'), 'navigate_to_pose': ActionClient(s, NavigateToPose, 'navigate_to_pose')}
        s.mgr = s.create_client(ManageLifecycleNodes, '/lifecycle_manager_navigation/manage_nodes')

    def now(s): return round(time.monotonic() - s.t0, 3)
    def w(s, k, **kw): s.ev.append(dict(t=s.now(), k=k, **kw))

    def pub_costmap(s):
        c = Costmap(); c.header.frame_id = 'odom'; c.header.stamp = s.get_clock().now().to_msg(); c.metadata.size_x = c.metadata.size_y = 60; c.metadata.resolution = 0.05
        c.metadata.origin.position.x = c.metadata.origin.position.y = -1.5; c.metadata.origin.orientation.w = 1.0; c.data = [0] * 3600; s.p_cost.publish(c)
        f = PolygonStamped(); f.header.frame_id = 'base_link'; f.header.stamp = c.header.stamp
        f.polygon.points = [Point32(x=x, y=y) for x, y in ((0.19, 0.14), (0.19, -0.14), (-0.19, -0.14), (-0.19, 0.14))]; s.p_fp.publish(f)

    def spin(s, sec):
        e = time.monotonic() + sec
        while time.monotonic() < e: rclpy.spin_once(s, timeout_sec=0.01)
    def call(s, cli, req, sec=30.0):
        f = cli.call_async(req); e = time.monotonic() + sec
        while not f.done() and time.monotonic() < e: rclpy.spin_once(s, timeout_sec=0.01)
        return f.result()
    def state(s, n):
        if not s.gs[n].wait_for_service(timeout_sec=1.0): return 'NO_SERVICE'
        r = s.call(s.gs[n], GetState.Request(), 5.0); return r.current_state.label if r else None
    def change(s, n, tid, label, timeout=40.0):
        t = s.now(); s.cs[n].wait_for_service(timeout_sec=5.0); r = s.call(s.cs[n], ChangeState.Request(transition=Transition(id=tid)), timeout)
        s.w('change_state', node=n, transition=label, success=bool(r and r.success), call_s=round(s.now() - t, 3)); return r is not None and r.success

    def goal(s, act, tag):
        cli = s.ac[act]
        if not cli.wait_for_server(timeout_sec=3.0): s.w('goal', act=act, tag=tag, server='NOT_AVAILABLE'); return None
        if act == 'spin': g = Spin.Goal(); g.target_yaw = 6.28; g.time_allowance = Duration(sec=40)
        elif act == 'follow_path':
            g = FollowPath.Goal(); g.controller_id = 'FollowPath'; g.goal_checker_id = 'goal_checker'; g.path = Path(); g.path.header.frame_id = 'odom'
            for i in range(41):
                p = PoseStamped(); p.header.frame_id = 'odom'; p.pose.position.x = 0.05 * i; p.pose.orientation.w = 1.0; g.path.poses.append(p)
        else: g = NavigateToPose.Goal(); g.pose.header.frame_id = 'map'; g.pose.pose.position.x = 1.0; g.pose.pose.orientation.w = 1.0
        f = cli.send_goal_async(g); e = time.monotonic() + 5
        while not f.done() and time.monotonic() < e: rclpy.spin_once(s, timeout_sec=0.01)
        h = f.result(); s.w('goal', act=act, tag=tag, accepted=bool(h and h.accepted), uuid=bytes(h.goal_id.uuid).hex()[:8] if h else None); return h

    def cmd_after(s, k, t_from, t_to):
        xs = [(t, v, w_) for t, v, w_ in s.cmd[k] if t_from <= t <= t_to]; nz = [x for x in xs if abs(x[1]) > 1e-6 or abs(x[2]) > 1e-6]
        return dict(msgs=len(xs), nonzero=len(nz), last_nonzero_after_s=round(nz[-1][0] - t_from, 3) if nz else None, first_zero_after_s=next((round(t - t_from, 3) for t, v, w_ in xs if abs(v) < 1e-6 and abs(w_) < 1e-6), None),
                    max_abs=round(max([max(abs(v), abs(w_)) for _, v, w_ in nz] or [0.0]), 3))


class Observer:
    """prototype of the proposed Gate cold-start rule (per action). Graph polled every 0.1 s."""
    def __init__(s, probe, name):
        s.p = probe; s.name = name; s.t_sub = probe.now(); s.ev = {a: [] for a in ACTIONS}; s.samples = {a: [] for a in ACTIONS}; s.gids = {a: [] for a in ACTIONS}
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        for a, node in ACTIONS.items():
            probe.create_subscription(GoalStatusArray, f'/{a}/_action/status', lambda m, a=a: s.samples[a].append((probe.now(), [(bytes(g.goal_info.goal_id.uuid).hex()[:8], ST.get(g.status)) for g in m.status_list])), qos)
        for node in set(ACTIONS.values()):
            probe.create_subscription(TransitionEvent, f'/{node}/transition_event', lambda m, node=node: [s.ev[a].append((probe.now(), m.goal_state.label)) for a, nd in ACTIONS.items() if nd == node], 10)
        s.poll(); probe.create_timer(0.1, s.poll)          # run2: graph known at subscription time (a TL sample may arrive before the first timer tick)

    def poll(s):
        for a in ACTIONS:
            g = tuple(sorted(bytes(x.endpoint_gid).hex()[:16] for x in s.p.get_publishers_info_by_topic(f'/{a}/_action/status')))
            if not s.gids[a] or s.gids[a][-1][1] != g: s.gids[a].append((s.p.now(), g))

    def continuous_since(s, a, t):
        """run2: the current single writer was already present at time t and NO writer appeared after t (writers may disappear: a SIGKILLed
        participant lingers in the graph until its DDS lease expires). Returns the writer tuple or None."""
        hist = s.gids[a]; before = [h for h in hist if h[0] <= t]
        if not before: return None
        at_t = set(before[-1][1]); seen_after = set().union(*[set(h[1]) for h in hist if h[0] > t]) if any(h[0] > t for h in hist) else set()
        cur = hist[-1][1]
        if len(cur) != 1 or cur[0] not in at_t or (seen_after - at_t): return None
        return cur

    def verdict(s, a):
        cur = s.gids[a][-1][1] if s.gids[a] else ()
        if not cur: return 'UNOBSERVED:no_writer'
        if len(cur) != 1: return 'UNOBSERVED:writers=%d' % len(cur)
        act = [t for t, lab in s.ev[a] if lab == 'active']
        if act:
            t_act = act[-1]
            writer_before = any(h[0] <= t_act - 0.05 and cur[0] in h[1] for h in s.gids[a])
            if writer_before and s.continuous_since(a, t_act) == cur and s.p.state(ACTIONS[a]) == 'active':
                since = [smp for t, smp in s.samples[a] if t >= t_act]
                if not since or not any(st in ACTIVE_ST for _, st in since[-1]): return 'IDLE_PROVEN_EL'
                return 'ACTIVE_GOALS_SINCE_PROOF'
        if s.samples[a]:
            t_s, smp = s.samples[a][-1]
            if s.continuous_since(a, t_s) == cur:
                return 'BLOCKED_ACTIVE_GOALS' if any(st in ACTIVE_ST for _, st in smp) else 'IDLE_PROVEN_ES'
            return 'UNOBSERVED:writer_changed_since_sample'
        return 'UNOBSERVED:no_event_no_sample'

    def all(s): return {a: s.verdict(a) for a in ACTIONS}


def start(n, files, out, logs):
    lg = open(os.path.join(out, f'{n}.log'), 'a'); logs[n] = subprocess.Popen([EXE[n], '--ros-args', '--params-file', files[n]] + REMAP[n], stdout=lg, stderr=subprocess.STDOUT, start_new_session=True)


def main():
    mode, out = sys.argv[1], sys.argv[2]; os.makedirs(out, exist_ok=True); files = params(out); procs = {}; R = dict(mode=mode, checks=[])
    rclpy.init(); P = Probe(out)
    def chk(name, observed, expected): R['checks'].append(dict(check=name, observed=observed, expected=expected, verdict='PASS' if observed == expected else 'FAIL')); P.w('check', name=name, observed=observed)
    try:
        if mode == 'phases':
            O1 = Observer(P, 'early'); P.spin(1.0)
            for n in EXE: start(n, files, out, procs)
            P.spin(3.0); R['verdict_before_configure'] = O1.all()
            for n in ('controller_server', 'behavior_server', 'bt_navigator'): P.change(n, Transition.TRANSITION_CONFIGURE, 'configure')
            P.spin(1.5); R['verdict_inactive'] = O1.all()
            for a in ('spin', 'follow_path', 'navigate_to_pose'): P.goal(a, 'while_inactive')
            chk('goals_rejected_while_inactive', [e['accepted'] for e in P.ev if e['k'] == 'goal' and e['tag'] == 'while_inactive'], [False, False, False])
            for n in ('controller_server', 'behavior_server', 'bt_navigator'): P.change(n, Transition.TRANSITION_ACTIVATE, 'activate')
            P.spin(1.5); R['verdict_after_first_start'] = O1.all()
            chk('first_start_all_IDLE_PROVEN_EL', sorted(set(R['verdict_after_first_start'].values())), ['IDLE_PROVEN_EL'])
            # B/C: each motion server deactivated while its goal runs
            for act, node, k in (('spin', 'behavior_server', 'behavior'), ('follow_path', 'controller_server', 'controller'), ('navigate_to_pose', 'bt_navigator', None)):
                h = P.goal(act, 'run'); P.spin(2.0); before = P.cmd_after(k, P.now() - 1.5, P.now()) if k else None
                td = P.now(); ok = P.change(node, Transition.TRANSITION_DEACTIVATE, 'deactivate'); t_inactive = P.now(); P.spin(1.0)
                term = [(t, smp) for t, smp in O1.samples[act] if t >= td and any(st not in ACTIVE_ST for _, st in smp if h and _ == bytes(h.goal_id.uuid).hex()[:8])]
                rec = dict(action=act, node=node, deactivate_ok=ok, deactivate_call_s=round(t_inactive - td, 3), terminal_status_after_s=round(term[0][0] - td, 3) if term else None,
                           terminal=[x for x in term[0][1] if h and x[0] == bytes(h.goal_id.uuid).hex()[:8]] if term else None,
                           cmd_before=before, cmd_after_deactivate=P.cmd_after(k, td, P.now()) if k else None, verdict_while_inactive=O1.verdict(act))
                if act == 'navigate_to_pose': rec['wait_status_on_behavior_server'] = O1.samples['wait'][-1] if O1.samples['wait'] else None
                P.change(node, Transition.TRANSITION_ACTIVATE, 'activate'); P.spin(1.5); rec['verdict_after_reactivate'] = O1.verdict(act); R.setdefault('deactivate_while_running', []).append(rec)
            # D: late observer; a goal started before it subscribed
            h = P.goal('spin', 'before_late_observer'); P.spin(1.0); O2 = Observer(P, 'late'); P.spin(2.0); R['late_observer_with_running_spin'] = O2.all()
            chk('late_observer_spin_blocked', R['late_observer_with_running_spin']['spin'], 'BLOCKED_ACTIVE_GOALS')
            chk('late_observer_has_no_EL', any(v == 'IDLE_PROVEN_EL' for v in R['late_observer_with_running_spin'].values()), False)
            if h: h.cancel_goal_async()
            P.spin(2.0); R['late_observer_after_owner_cancel'] = O2.all(); chk('late_observer_spin_after_cancel', R['late_observer_after_owner_cancel']['spin'], 'IDLE_PROVEN_ES')
            # E: behavior_server SIGKILL + restart -> new writer GID; the old ACTIVE event must not carry over
            g_old = O1.gids['spin'][-1][1]; os.killpg(procs['behavior_server'].pid, signal.SIGKILL); procs['behavior_server'].wait(); P.spin(3.0)
            R['after_kill'] = {a: O1.verdict(a) for a in ('spin', 'wait')}
            start('behavior_server', files, out, procs); P.spin(3.0); P.change('behavior_server', Transition.TRANSITION_CONFIGURE, 'configure'); P.spin(1.0)
            R['restarted_inactive'] = {a: O1.verdict(a) for a in ('spin', 'wait')}; g_new = tuple(sorted(set(O1.gids['spin'][-1][1]) - set(g_old)))
            chk('restart_changes_writer_gid', len(g_new) == 1, True)
            chk('restarted_not_proven_before_activation', any(v.startswith('IDLE') for v in R['restarted_inactive'].values()), False)
            P.change('behavior_server', Transition.TRANSITION_ACTIVATE, 'activate'); P.spin(1.5); R['restarted_active_immediately'] = {a: O1.verdict(a) for a in ('spin', 'wait')}
            t_k = P.now(); e = time.monotonic() + 40                                   # how long the killed participant's writer stays in the graph
            while time.monotonic() < e and set(g_old) & set(O1.gids['spin'][-1][1]): P.spin(0.5)
            R['ghost_writer_gone_after_activation_s'] = None if set(g_old) & set(O1.gids['spin'][-1][1]) else round(P.now() - t_k, 2)
            R['ghost_history'] = O1.gids['spin'][-6:]; P.spin(0.5); R['restarted_active'] = {a: O1.verdict(a) for a in ('spin', 'wait')}
            chk('restarted_activation_seen_EL', sorted(set(R['restarted_active'].values())), ['IDLE_PROVEN_EL'])
        else:
            mgr = os.path.join(out, 'lifecycle_manager.yaml'); open(mgr, 'w').write("lifecycle_manager_navigation:\n  ros__parameters:\n    autostart: true\n    node_names: ['controller_server', 'behavior_server', 'bt_navigator']\n    bond_timeout: 4.0\n")
            O1 = Observer(P, 'early'); P.spin(1.0)
            for n in EXE: start(n, files, out, procs)
            lg = open(os.path.join(out, 'lifecycle_manager.log'), 'w')
            procs['lifecycle_manager'] = subprocess.Popen(['/opt/ros/humble/lib/nav2_lifecycle_manager/lifecycle_manager', '--ros-args', '--params-file', mgr, '-r', '__node:=lifecycle_manager_navigation'], stdout=lg, stderr=subprocess.STDOUT, start_new_session=True)
            e = time.monotonic() + 40
            while time.monotonic() < e and P.state('bt_navigator') != 'active': P.spin(0.5)
            P.spin(1.5); R['verdict_after_manager_startup'] = O1.all(); chk('startup_all_IDLE_PROVEN_EL', sorted(set(R['verdict_after_manager_startup'].values())), ['IDLE_PROVEN_EL'])
            hs = {a: P.goal(a, 'run') for a in ('spin', 'follow_path', 'navigate_to_pose')}; P.spin(2.0)
            td = P.now(); r = P.call(P.mgr, ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.PAUSE), 90.0); t_done = P.now(); P.spin(1.0)
            R['pause'] = dict(success=bool(r and r.success), call_s=round(t_done - td, 3), states={n: P.state(n) for n in EXE},
                              cmd_behavior=P.cmd_after('behavior', td, P.now()), cmd_controller=P.cmd_after('controller', td, P.now()),
                              terminal={a: next(((round(t - td, 3), smp) for t, smp in O1.samples[a] if t >= td and hs[a] and any(u == bytes(hs[a].goal_id.uuid).hex()[:8] and st not in ACTIVE_ST for u, st in smp)), None) for a in hs})
            td2 = P.now(); r = P.call(P.mgr, ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.RESUME), 60.0)
            R['resume'] = dict(success=bool(r and r.success), call_s=round(P.now() - td2, 3)); P.spin(1.5); R['verdict_after_resume'] = O1.all()
            chk('resume_all_IDLE_PROVEN_EL', sorted(set(R['verdict_after_resume'].values())), ['IDLE_PROVEN_EL'])
            chk('pause_terminal_for_all_goals', all(R['pause']['terminal'][a] is not None for a in hs), True)
    finally:
        R['events'] = P.ev; R['gids'] = {k: v.gids for k, v in [('early', O1)]}
        json.dump(R, open(os.path.join(out, 'probe.json'), 'w'), indent=1, default=str)
        for p in procs.values():
            try: os.killpg(p.pid, signal.SIGINT)
            except ProcessLookupError: pass
        time.sleep(1.5)
        for p in procs.values():
            try: os.killpg(p.pid, signal.SIGKILL)
            except ProcessLookupError: pass
        P.destroy_node(); rclpy.shutdown()
    for c in R['checks']: print(c['verdict'], c['check'], c['observed'])
    for k in ('deactivate_while_running', 'pause', 'resume'):
        if k in R: print(k, json.dumps(R[k], default=str)[:1500])


if __name__ == '__main__':
    main()
