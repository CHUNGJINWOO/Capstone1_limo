#!/usr/bin/env python3
"""nav2_lifecycle_probe.py - checks the cold-start evidence assumptions (E-L) on a REAL Humble Nav2 binary (behavior_server, 'wait' behavior only:
no TF, no costmap data, no velocity output path to any robot). Isolated graph (ROS_LOCALHOST_ONLY=1, own ROS_DOMAIN_ID). Steps:
 1 start behavior_server (unconfigured)   2 configure   3 send Wait goal while INACTIVE (expect REJECT)   4 activate (observe transition_event)
 5 send Wait 20 s goal (expect ACCEPT, EXECUTING in status)   6 deactivate while executing (expect a terminal status, goal not active)
 7 activate again (observe transition_event; status writer GID unchanged?)   8 send a short goal (ACCEPT)   9 shut down
Records QoS of /behavior_server/transition_event and /wait/_action/status, writer GIDs per step, and all status samples. Test-only.
usage: source /opt/ros/humble/setup.bash; ROS_DOMAIN_ID=<free> ROS_LOCALHOST_ONLY=1 PYTHONNOUSERSITE=1 python3 tools/nav2_lifecycle_probe.py <out_dir>"""
import json, os, signal, subprocess, sys, time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from action_msgs.msg import GoalStatusArray
from lifecycle_msgs.msg import TransitionEvent, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.action import Wait
from builtin_interfaces.msg import Duration

PARAMS = """behavior_server:
  ros__parameters:
    costmap_topic: local_costmap/costmap_raw
    footprint_topic: local_costmap/published_footprint
    cycle_frequency: 10.0
    behavior_plugins: ["wait"]
    wait:
      plugin: "nav2_behaviors/Wait"
    global_frame: odom
    robot_base_frame: base_link
    transform_tolerance: 0.1
"""
ST = {0: 'UNKNOWN', 1: 'ACCEPTED', 2: 'EXECUTING', 3: 'CANCELING', 4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}


def main():
    out = sys.argv[1]; os.makedirs(out, exist_ok=True); pf = os.path.join(out, 'behavior_server.yaml'); open(pf, 'w').write(PARAMS)
    lg = open(os.path.join(out, 'behavior_server.log'), 'w')
    srv = subprocess.Popen(['/opt/ros/humble/lib/nav2_behaviors/behavior_server', '--ros-args', '--params-file', pf], stdout=lg, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init(); n = Node('nav2_lifecycle_probe'); ev = []; t0 = time.monotonic(); R = dict(steps=[])
    w = lambda k, **kw: (ev.append(dict(t=round(time.monotonic() - t0, 3), k=k, **kw)), None)[1]
    n.create_subscription(TransitionEvent, '/behavior_server/transition_event', lambda m: w('transition', start=m.start_state.label, goal=m.goal_state.label, id=m.transition.id), 10)
    n.create_subscription(GoalStatusArray, '/wait/_action/status', lambda m: w('status', goals=[(bytes(g.goal_info.goal_id.uuid).hex()[:8], ST.get(g.status)) for g in m.status_list]),
                          QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
    cs = n.create_client(ChangeState, '/behavior_server/change_state'); gs = n.create_client(GetState, '/behavior_server/get_state'); ac = ActionClient(n, Wait, 'wait')
    def spin(sec):
        e = time.monotonic() + sec
        while time.monotonic() < e: rclpy.spin_once(n, timeout_sec=0.02)
    def call(cli, req, sec=10.0):
        f = cli.call_async(req); e = time.monotonic() + sec
        while not f.done() and time.monotonic() < e: rclpy.spin_once(n, timeout_sec=0.02)
        return f.result()
    def state(): r = call(gs, GetState.Request()); return r.current_state.label if r else None
    def change(tid, label): r = call(cs, ChangeState.Request(transition=Transition(id=tid))); w('change_state', transition=label, success=bool(r and r.success)); spin(0.5)
    def graph(tag):
        info = lambda tp, pubs: [dict(node=x.node_name, gid=bytes(x.endpoint_gid).hex()[:16], durability=str(x.qos_profile.durability).split('.')[-1], reliability=str(x.qos_profile.reliability).split('.')[-1],
                                      depth=x.qos_profile.depth) for x in (n.get_publishers_info_by_topic(tp) if pubs else n.get_subscriptions_info_by_topic(tp))]
        R['steps'].append(dict(tag=tag, state=state(), status_writers=info('/wait/_action/status', True), transition_event_writers=info('/behavior_server/transition_event', True)))
    def goal(sec, tag):
        g = Wait.Goal(); g.time = Duration(sec=int(sec), nanosec=int((sec % 1) * 1e9))
        if not ac.wait_for_server(timeout_sec=3.0): w('goal', tag=tag, server='not_available'); return None
        f = ac.send_goal_async(g); e = time.monotonic() + 5
        while not f.done() and time.monotonic() < e: rclpy.spin_once(n, timeout_sec=0.02)
        h = f.result(); w('goal', tag=tag, accepted=bool(h and h.accepted), uuid=bytes(h.goal_id.uuid).hex()[:8] if h else None); return h
    try:
        e = time.monotonic() + 15
        while not cs.wait_for_service(timeout_sec=0.2) and time.monotonic() < e: pass
        spin(1.0); graph('1_unconfigured')
        change(Transition.TRANSITION_CONFIGURE, 'configure'); spin(1.0); graph('2_inactive')
        goal(5.0, '3_goal_while_inactive'); spin(1.0)
        change(Transition.TRANSITION_ACTIVATE, 'activate'); spin(1.0); graph('4_active')
        goal(20.0, '5_long_goal'); spin(1.5); graph('5_executing')
        change(Transition.TRANSITION_DEACTIVATE, 'deactivate'); spin(3.0); graph('6_deactivated')
        change(Transition.TRANSITION_ACTIVATE, 'activate'); spin(1.0); graph('7_reactivated')
        goal(0.5, '8_short_goal'); spin(2.0); graph('8_after_short_goal')
    finally:
        R['events'] = ev; json.dump(R, open(os.path.join(out, 'probe.json'), 'w'), indent=1)
        os.killpg(srv.pid, signal.SIGINT); time.sleep(1.0)
        try: os.killpg(srv.pid, signal.SIGKILL)
        except ProcessLookupError: pass
        n.destroy_node(); rclpy.shutdown()
    for s in R['steps']: print(s['tag'], s['state'], [(x['gid'], x['durability'], x['reliability'], x['depth']) for x in s['status_writers']], [(x['durability'], x['reliability'], x['depth']) for x in s['transition_event_writers']])
    for e_ in ev: print(e_)


if __name__ == '__main__':
    main()
