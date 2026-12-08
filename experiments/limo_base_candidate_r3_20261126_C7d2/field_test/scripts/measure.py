"""r2 잠금 시험 측정 노드(읽기 전용 구독만, 아무것도 발행하지 않음).
메시지마다 수신 ROS 시각·header stamp·steady 시각을 CSV로 남기고, 명령 토픽에 메시지가 오면 따로 기록한다."""
import csv, json, math, sys, time
import rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from limo_msgs.msg import LimoStatus
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan
from geometry_msgs.msg import Twist
out = sys.argv[1]; dur = float(sys.argv[2])
rclpy.init(); n = rclpy.create_node('r2_locked_measure_q6m7')
f = open(f'{out}/samples.csv', 'w', newline=''); w = csv.writer(f)
w.writerow(['topic', 'recv_ros_ns', 'stamp_ns', 'steady_ns', 'extra'])
cmds = open(f'{out}/cmd_messages.csv', 'w'); cmds.write('topic,recv_ros_ns,lin_x,lin_y,ang_z\n')
first_odom = {}
first_imu = {}
def on_imu(m):
    if not first_imu:
        q = m.orientation
        first_imu.update(x=q.x, y=q.y, z=q.z, w=q.w, yaw=math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
    rec('/imu', m)
def rec(topic, m, extra=''):
    w.writerow([topic, n.get_clock().now().nanoseconds, m.header.stamp.sec * 10**9 + m.header.stamp.nanosec, time.monotonic_ns(), extra])
def on_odom(m):
    q = m.pose.pose.orientation; yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    if not first_odom: first_odom.update(yaw=yaw, x=m.pose.pose.position.x, y=m.pose.pose.position.y)
    rec('/odom', m, f'{yaw:.6f}')
rel = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(LimoStatus, '/limo_status', lambda m: rec('/limo_status', m, f'{m.battery_voltage:.2f}|{m.error_code}|{m.motion_mode}|{m.vehicle_state}|{m.control_mode}'), rel)
n.create_subscription(Imu, '/imu', on_imu, rel)
n.create_subscription(Odometry, '/odom', on_odom, rel)
n.create_subscription(Odometry, '/odom_nav2', lambda m: rec('/odom_nav2', m), rel)
n.create_subscription(LaserScan, '/scan', lambda m: rec('/scan', m), qos_profile_sensor_data)
for t in ('/mapping_driver_locked_cmd', '/cmd_vel', '/limo/cmd_vel', '/limo_driver/cmd_vel'):
    n.create_subscription(Twist, t, lambda m, t=t: (cmds.write(f'{t},{n.get_clock().now().nanoseconds},{m.linear.x},{m.linear.y},{m.angular.z}\n'), cmds.flush()), rel)
end = time.monotonic() + dur
while time.monotonic() < end and rclpy.ok():
    rclpy.spin_once(n, timeout_sec=0.1)
f.close(); cmds.close()
json.dump({'first_odom': first_odom, 'first_imu': first_imu}, open(f'{out}/first_odom.json', 'w'))
n.destroy_node(); rclpy.shutdown()
