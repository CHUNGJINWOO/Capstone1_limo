#!/usr/bin/env python3
"""gate_epoch_unit_test.py - deterministic in-process test of the Gate fault bookkeeping (fault_epoch / fault_latched / fault_goals / boot id).
The REAL stall_detector_node.py (fixed2 or a candidate file) is imported read-only; a node is created (no spin, own ROS_DOMAIN_ID, localhost only) and
control_loop() is called directly while the test sets the input timestamps / values the Gate reads. No robot, no other process.
Cases: sustained sensor fault (epoch must not grow per tick), SENSOR_TIMEOUT <-> ICP_DEGRADED flapping, STALL entry, reset then new fault, goal capture.
usage: source /opt/ros/humble/setup.bash; ROS_DOMAIN_ID=219 PYTHONNOUSERSITE=1 python3 tools/gate_epoch_unit_test.py <gate.py> <label> <out.json> [k=v params]"""
import importlib.util, json, os, sys, time
os.environ.setdefault('ROS_LOCALHOST_ONLY', '1')
import rclpy
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from action_msgs.msg import GoalStatusArray, GoalStatus

path, label, out = sys.argv[1], sys.argv[2], sys.argv[3]
extra = {}
for kv in sys.argv[4:]:
    k, v = kv.split('=', 1); extra[k] = json.loads(v)
spec = importlib.util.spec_from_file_location('gate_under_test', path); G = importlib.util.module_from_spec(spec); spec.loader.exec_module(G)
rclpy.init()
base = dict(depth_mode='disabled', require_lidar_odom=True, require_wheel_odom=False, estimator_odom_topic='', stall_confirm_duration_sec=0.0, startup_ready_hold_sec=0.0,
            latch_safety_faults=True, latch_icp_degraded=True, block_resume_of_fault_goals=True, require_operator_unlatch=False, tf_checks=[''])
base.update(extra)
ov = [Parameter(k, value=v) for k, v in base.items()]


def fresh_node():
    # StallDetectorNode.__init__ calls super().__init__('stall_detector_node'); pass overrides by temporarily wrapping Node.__init__
    orig = rclpy.node.Node.__init__
    def init(self, name, **kw): orig(self, name, parameter_overrides=ov, **kw)
    rclpy.node.Node.__init__ = init
    try: n = G.StallDetectorNode()
    finally: rclpy.node.Node.__init__ = orig
    n.timer.cancel(); return n


def now(n): return n.get_clock().now().nanoseconds * 1e-9


def feed(n, scan=True, lidar=True, icp_ok=True, cmd=(0.0, 0.0), wheel=0.0, lidar_speed=None):
    t = now(n); cm = Twist(); cm.linear.x, cm.angular.z = cmd
    n.latest_cmd = cm; n.last_cmd_sim_t = t
    n.last_scan_sim_t = t if scan else t - 2.0; n.streams['scan'].on(t, t)
    n.last_lidar_sim_t = t if lidar else t - 2.0; n.streams['lidar_odom'].on(t, t)
    n.last_icp_diag_sim_t = t; n.last_icp_inliers = 300.0 if icp_ok else 10.0
    n.wheel_vx = wheel; n.lidar_speed_short = (abs(wheel) if lidar_speed is None else lidar_speed)


def tick(n, k=1, **kw):
    for _ in range(k): feed(n, **kw); n.control_loop()
    return (G.STATE_NAMES[n.state], n.fault_epoch, n.fault_latched, len(n.fault_goals))


def goals(n, ids):
    a = GoalStatusArray()
    for i in ids:
        g = GoalStatus(); g.goal_info.goal_id.uuid = list(bytes([i]) + bytes(15)); g.status = 2; a.status_list.append(g)
    n.cb_nav_status(a)


R = {}
# arm
n = fresh_node(); goals(n, [1]); R['arm'] = tick(n, 5)
# 1. sustained sensor fault for 200 ticks while a goal is active
seq = [tick(n, 1, scan=False, cmd=(0.15, 0.0)) for _ in range(200)]
R['sustained_sensor_fault'] = dict(first=seq[0], last=seq[-1], distinct_epochs=sorted({s[1] for s in seq}))
# 2. flapping between SENSOR_TIMEOUT and ICP_DEGRADED (each tick alternates which fault is present) for 40 ticks
seq = [tick(n, 1, scan=(k % 2 == 1), icp_ok=False, cmd=(0.15, 0.0)) for k in range(40)]
R['flapping_sensor_icp'] = dict(states=sorted({s[0] for s in seq}), epochs_first_last=(seq[0][1], seq[-1][1]), distinct_epochs=len({s[1] for s in seq}))
# 3. reset, re-arm (goal 1 still active -> must stay INITIALIZING), end goal 1, re-arm, then a stall
rr = n.cb_reset_latch(None, type('R', (), {'success': None, 'message': ''})())
R['after_reset_goal1_active'] = tick(n, 20)
goals(n, []); R['after_goal1_ended'] = tick(n, 5)
goals(n, [2]); s1 = tick(n, 3, cmd=(0.15, 0.0), wheel=0.15, lidar_speed=0.0); s2 = tick(n, 10, cmd=(0.15, 0.0), wheel=0.15, lidar_speed=0.0)
R['stall'] = dict(after_3=s1, after_13=s2)
# 4. a new goal appears while stall-latched, then reset
goals(n, [2, 3]); R['goal_during_latch'] = tick(n, 5, cmd=(0.15, 0.0), wheel=0.15, lidar_speed=0.0)
n.cb_reset_latch(None, type('R', (), {'success': None, 'message': ''})()); goals(n, [3]); R['after_reset_goal3_active'] = tick(n, 20)
R['boot_id'] = getattr(n, 'boot_id', None)
n2 = fresh_node(); R['second_instance'] = dict(epoch=n2.fault_epoch, boot_id=getattr(n2, 'boot_id', None))
json.dump(dict(gate=path, label=label, params=base, results=R), open(out, 'w'), indent=1, default=str)
print(label); [print(' ', k, v) for k, v in R.items()]
