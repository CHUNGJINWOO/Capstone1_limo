"""Test-only sensor feed for an isolated Safety Gate (never on a robot): /scan, /odom, /odom_nav2, /odometry/lidar_odom at 20 Hz."""
import math, os, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray
import time
# SIM_DRIVER_TIMEOUT: seconds after the last Gate output at which the simulated driver stops (default 0.3 = unchanged); 0 = the driver
# HOLDS the last command forever (worst case, like Ignition DiffDrive without a timeout). Test-only robot model.
DRV_TIMEOUT = float(os.environ.get('SIM_DRIVER_TIMEOUT', '0.3'))
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1' and os.environ.get('ROS_DOMAIN_ID') not in (None, '', '0', '77')
rclpy.init(); n = Node('gate_r11_fake_sensors')
scan = n.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
odoms = [n.create_publisher(Odometry, t, 20) for t in ('/odom', '/odom_nav2', '/odometry/lidar_odom')]
st8 = {'x': 0., 'th': 0., 'v': 0., 'w': 0., 't': 0.}
def on_cmd(m): st8.update(v=m.linear.x if math.isfinite(m.linear.x) else 0., w=m.angular.z if math.isfinite(m.angular.z) else 0., t=time.monotonic())
n.create_subscription(Twist, '/cmd_vel_locked', on_cmd, 10)
def tick():
    if DRV_TIMEOUT > 0 and time.monotonic() - st8['t'] > DRV_TIMEOUT: st8['v'] = st8['w'] = 0.
    st8['x'] += st8['v'] * .05; st8['th'] += st8['w'] * .05
    st = n.get_clock().now().to_msg()
    s = LaserScan(); s.header.stamp, s.header.frame_id = st, 'laser'; s.angle_min, s.angle_max = -math.pi, math.pi
    s.angle_increment = 2 * math.pi / 359; s.range_min, s.range_max = .12, 8.; s.ranges = [3.0] * 360; scan.publish(s)
    for p in odoms:
        o = Odometry(); o.header.stamp, o.header.frame_id, o.child_frame_id = st, 'odom', 'base_footprint'; o.pose.pose.position.x = st8['x']; o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(st8['th'] / 2), math.cos(st8['th'] / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = st8['v'], st8['w']; p.publish(o)
truth = n.create_publisher(Float64MultiArray, '/e2e/ground_truth', 10)
n.create_timer(.05, tick)
n.create_timer(.02, lambda: truth.publish(Float64MultiArray(data=[st8['x'], st8['th'], st8['v'], st8['w'], time.time()])))
try: rclpy.spin(n)
except KeyboardInterrupt: pass
