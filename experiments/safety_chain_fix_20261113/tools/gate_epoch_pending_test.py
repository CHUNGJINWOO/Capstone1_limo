#!/usr/bin/env python3
"""gate_epoch_pending_test.py - can the candidate Gate be NORMAL (motion possible) while its fault epoch is not yet persisted?
In-process (no spin, own ROS_DOMAIN_ID): non-latched configuration, healthy inputs, the epoch writer is slowed by <delay_s> (monkeypatched _persist_epoch,
test-only), then a sensor fault (scan stale) that clears after 0.2 s. Every control_loop tick records (state, fault_epoch in memory, published epoch).
violation = a tick with state NORMAL while published epoch != in-memory epoch. Also checks that the Gate returns to NORMAL once the write is done.
usage: source /opt/ros/humble/setup.bash; ROS_DOMAIN_ID=219 PYTHONNOUSERSITE=1 python3 tools/gate_epoch_pending_test.py <gate.py> <label> <out.json> <work_dir> [delay_s]"""
import importlib.util, json, os, sys, time
os.environ.setdefault('ROS_LOCALHOST_ONLY', '1')
import rclpy
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist

path, label, out, work = sys.argv[1:5]; delay = float(sys.argv[5]) if len(sys.argv) > 5 else 1.0
os.makedirs(work, exist_ok=True); f = os.path.join(work, f'{label}_epoch.json')
if os.path.exists(f): os.remove(f)
spec = importlib.util.spec_from_file_location('g', path); G = importlib.util.module_from_spec(spec); spec.loader.exec_module(G)
rclpy.init()
ov = [Parameter(k, value=v) for k, v in dict(depth_mode='disabled', require_lidar_odom=True, require_wheel_odom=False, estimator_odom_topic='', tf_checks=[''],
                                              startup_ready_hold_sec=0.0, latch_safety_faults=False, require_operator_unlatch=False, epoch_state_file=f).items()]
orig = rclpy.node.Node.__init__
def init(self, name, **kw): orig(self, name, parameter_overrides=ov, **kw)
rclpy.node.Node.__init__ = init
n = G.StallDetectorNode(); n.timer.cancel(); rclpy.node.Node.__init__ = orig
slow = n._persist_epoch
def slowed(e): time.sleep(delay); slow(e)
n._persist_epoch = slowed                                  # test-only: emulate a slow disk for fault-time writes (the boot write already happened)
pub = n.published_epoch if hasattr(n, 'published_epoch') else (lambda: n.fault_epoch)
def now(): return n.get_clock().now().nanoseconds * 1e-9
def tick(scan=True):
    t = now(); n.latest_cmd = Twist(); n.last_cmd_sim_t = t
    n.last_scan_sim_t = t if scan else t - 2.0; n.streams['scan'].on(t, t); n.last_lidar_sim_t = t; n.streams['lidar_odom'].on(t, t)
    n.last_icp_diag_sim_t = t; n.last_icp_inliers = 300.0; n.control_loop()
    return (round(time.monotonic() - t0, 3), G.STATE_NAMES[n.state], n.fault_epoch, pub())
t0 = time.monotonic(); rows = []
for _ in range(10): rows.append(tick()); time.sleep(0.02)
armed = rows[-1][1]
e = time.monotonic() + 0.2
while time.monotonic() < e: rows.append(tick(scan=False)); time.sleep(0.02)
e = time.monotonic() + delay + 1.5
while time.monotonic() < e: rows.append(tick()); time.sleep(0.02)
viol = [r for r in rows if r[1] == 'NORMAL' and r[3] != r[2]]
first_normal_after_fault = next((r for r in rows[10:] if r[1] == 'NORMAL'), None)
res = dict(label=label, gate=path, writer_delay_s=delay, armed_before_fault=armed, fault_entered=any(r[1] != 'NORMAL' for r in rows[10:]),
           normal_with_unpersisted_epoch_ticks=len(viol), first_violation=viol[0] if viol else None, first_normal_after_fault=first_normal_after_fault,
           final=rows[-1], verdict='PASS' if (armed == 'NORMAL' and not viol and rows[-1][1] == 'NORMAL' and rows[-1][2] == rows[-1][3]) else 'FAIL', rows=rows)
json.dump(res, open(out, 'w'), indent=1); print(json.dumps({k: v for k, v in res.items() if k != 'rows'}))
n.destroy_node(); rclpy.shutdown()
