"""Test-only /cmd_vel_raw writer. Usage: twist_pub.py VX WZ [RATE_HZ]; node name via --ros-args -r __node:=NAME.
VX/WZ accept nan/inf. Publishes until SIGINT/SIGTERM."""
import os, sys, rclpy
from geometry_msgs.msg import Twist
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1' and os.environ.get('ROS_DOMAIN_ID') not in (None, '', '0', '77')
args = rclpy.utilities.remove_ros_args(sys.argv)
rclpy.init(args=sys.argv); n = rclpy.create_node('gate_r11_twist_pub')
pub = n.create_publisher(Twist, os.environ.get('TWIST_TOPIC', '/cmd_vel_raw'), 10)
import json, time
if args[1].startswith('['):        # schedule: [[t_s, vx, wz], ...] relative to start
    sched, rate = json.loads(args[1]), float(args[2] if len(args) > 2 else 20)
else:
    sched, rate = [[0, args[1], args[2]]], float(args[3] if len(args) > 3 else 20)
import signal
t0 = time.monotonic(); hold = [False]
signal.signal(signal.SIGUSR1, lambda *_: hold.__setitem__(0, not hold[0]))   # toggle: publish zero (like the Arbiter while the Gate is not NORMAL)
def tick():
    t = time.monotonic() - t0; cur = [r for r in sched if r[0] <= t][-1]
    m = Twist()
    if not hold[0]: m.linear.x, m.angular.z = float(cur[1]), float(cur[2])
    pub.publish(m)
n.create_timer(1.0 / rate, tick)
try: rclpy.spin(n)
except KeyboardInterrupt: pass
