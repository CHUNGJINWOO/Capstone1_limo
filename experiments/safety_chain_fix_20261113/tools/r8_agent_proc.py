"""r8_agent_proc.py (from r7_agent_proc.py, 2026-11-16) - SIM_ONLY process wrapper around the Codex Robot Agent for tools/gate_r7_integration.py (2026-11-16).

Imports (never modifies) fleet_control/agent/limo_robot_agent: RosRobot + AgentCore, wired exactly like agent_node.main, except (TEST ONLY):
  * context_fn = SIM_ONLY fixture (operation NAVIGATION / verified map / CONFIRMED localization). No real producer exists; this is NOT evidence.
  * use_sim_time:=true for every node of this process (required by the Agent's SIM_GATED motor-path exception); /clock comes from the driver.
  * period_s 0.3 s; snapshots of robot.snapshot() are appended to --snap as JSON lines (monotonic clock shared with the driver).
r8 additions (TEST ONLY, not a Codex interface): a supervisor-heartbeat RESPONDER that runs on the Agent's own RosRobot node and executor:
  every Gate challenge on /stall_detector/supervisor_challenge is answered on /stall_detector/supervisor_heartbeat with
  {gate_boot_id, nonce, agent_boot_id, agent_seq, execution_allowed=AgentCore.is_execution_allowed(), lease_epoch, owned_goal_uuids}.
  It lives and dies with the Agent process (SIGKILL / SIGSTOP stop it). SIGUSR1 toggles muting (alive process, no heartbeat);
  SIGUSR2 re-publishes every heartbeat captured in --replay-file (delayed / previous-generation messages) from this same endpoint.
  Sent heartbeats are appended to --hb-log. Codex Agent modules are imported, not modified; sim_nav_evidence_actions as in Codex B4n8.
Refuses to run outside a private network namespace (only 'lo')."""
import argparse, json, os, signal, socket, sys, threading, time
sys.dont_write_bytecode = True
_private = os.environ.get('CAPSTONE_PRIVATE_ROS_TEST') == '1' and {n for _, n in socket.if_nameindex()} == {'lo'}
_gazebo = os.environ.get('CAPSTONE_GAZEBO_SIM') == '1' and os.environ.get('ROS_LOCALHOST_ONLY') == '1' and os.environ.get('ROS_DOMAIN_ID') not in (None, '', '0')
if not (_private or _gazebo):   # Gazebo runs (tools/run_office_r7.py) stay on the host: localhost-only DDS, explicit non-default domain
    raise SystemExit('refusing: private network namespace or localhost-only Gazebo SIM environment required')
REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'fleet_control', 'agent', 'limo_robot_agent'))
import rclpy
from rclpy.executors import MultiThreadedExecutor
from limo_robot_agent.core import AgentCore
from limo_robot_agent.ros_adapter import RosRobot

ap = argparse.ArgumentParser()
ap.add_argument('--server', required=True); ap.add_argument('--token-file', required=True); ap.add_argument('--state-dir', required=True)
ap.add_argument('--boot', required=True); ap.add_argument('--snap', required=True)
ap.add_argument('--hb-log', default=''); ap.add_argument('--replay-file', default=''); ap.add_argument('--start-muted', action='store_true')
a = ap.parse_args()
SIM_CONTEXT = {'operation': {'operation_mode': 'NAVIGATION', 'operation_revision': 1},
               'map': {'map_verified': True, 'map_version_id': 'sim-fixture-map', 'map_epoch': 1},
               'localization': {'localization_status': 'CONFIRMED', 'localization_map_version_id': 'sim-fixture-map', 'localization_epoch': 1}}


def log(m): print(f'{time.monotonic():.3f} agent[{a.boot}]: {m}', flush=True)


def main():
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    robot = RosRobot(allow_missions=True, mode='sim', simulated=True, allow_sim_safety_gate=True, sim_nav_evidence_actions=('navigate_to_pose',), robot_id='r', agent_boot_id=a.boot,
                     cancel_result_timeout_s=5.0, disconnect_cancel_after_s=3.0)
    robot.context_fn = lambda: json.loads(json.dumps(SIM_CONTEXT))          # SIM_ONLY fixture
    ex = MultiThreadedExecutor(num_threads=4); ex.add_node(robot); threading.Thread(target=ex.spin, daemon=True).start()
    token = open(a.token_file).read().strip()
    agent = AgentCore('r', a.server, token, robot.snapshot, robot, {'boot_id': a.boot, 'mode': 'sim', 'simulated': True, 'wrapper': 'r8_agent_proc SIM_ONLY'},
                      a.state_dir, map_fn=None, period_s=0.3, log=log, require_safety_context=True)
    robot.execution_allowed = agent.is_execution_allowed; robot.session_fn = agent.session_snapshot; robot.on_command_meta = agent.record_command_meta
    stop = threading.Event()
    # ---- r8 SIM_ONLY supervisor heartbeat responder (on the Agent's own node / executor)
    from std_msgs.msg import String
    hb = dict(seq=0, muted=a.start_muted); hb_pub = robot.create_publisher(String, '/stall_detector/supervisor_heartbeat', 10)
    hbf = open(a.hb_log, 'a') if a.hb_log else None
    def on_challenge(m):
        if hb['muted']: return
        try: c = json.loads(m.data)
        except Exception: return
        hb['seq'] += 1; sess = agent.session_snapshot(); lease = sess.get('lease') or {}
        with robot.lock: owned = [robot.active.get('goal_uuid')] if robot.active and robot.active.get('goal_uuid') else []
        d = {'contract': 'agent-supervisor-heartbeat/0-sim', 'gate_boot_id': c.get('gate_boot_id'), 'nonce': c.get('nonce'), 'agent_boot_id': a.boot, 'agent_seq': hb['seq'],
             'execution_allowed': bool(agent.is_execution_allowed()), 'lease_epoch': lease.get('epoch'), 'owned_goal_uuids': owned, 'sent_mono_ns': time.monotonic_ns()}
        txt = json.dumps(d); hb_pub.publish(String(data=txt))
        if hbf: hbf.write(txt + '\n'); hbf.flush()
    robot.create_subscription(String, '/stall_detector/supervisor_challenge', on_challenge, 10)
    def on_usr1(*_): hb['muted'] = not hb['muted']; log(f"heartbeat muted={hb['muted']}")
    def on_usr2(*_):
        def go():
            n = 0
            for ln in open(a.replay_file).read().splitlines():
                if ln.strip(): hb_pub.publish(String(data=ln)); n += 1; time.sleep(0.005)
            log(f'replayed {n} captured heartbeats from {a.replay_file}')
        threading.Thread(target=go, daemon=True).start()
    signal.signal(signal.SIGUSR1, on_usr1); signal.signal(signal.SIGUSR2, on_usr2)

    def snaps():
        with open(a.snap, 'a') as f:
            while not stop.is_set():
                try:
                    s = robot.snapshot(); s.pop('map', None)
                    with robot.lock: act = dict(goal_uuid=robot.active.get('goal_uuid'), cancel_requested=bool(robot.active.get('cancel_requested'))) if robot.active else None
                    with agent.lock: jr = {k: dict(status=v.get('status'), goal_uuid=v.get('goal_uuid'), sub=v.get('submission_uncertainty')) for k, v in agent.seen.items()}
                    f.write(json.dumps(dict(mono=time.monotonic(), boot=a.boot, snap=s, active=act, journal=jr), default=str) + '\n'); f.flush()
                except Exception as e:
                    f.write(json.dumps(dict(mono=time.monotonic(), boot=a.boot, error=repr(e))) + '\n')
                stop.wait(0.25)
    threading.Thread(target=snaps, daemon=True).start()
    log('started (SIM_ONLY wrapper)')
    try: agent.run()
    finally:
        stop.set(); agent.stop(); ex.shutdown(); robot.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__':
    main()
