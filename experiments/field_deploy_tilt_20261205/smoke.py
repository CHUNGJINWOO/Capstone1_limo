"""노트북 격리(도메인 77, localhost) 연기 시험: 가짜 IMU/스캔으로 노드 출력 확인. 로봇과 무관."""
import math, time, numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
rclpy.init(); n = rclpy.create_node('smoke'); got = []
n.create_subscription(LaserScan, '/scan_leveled', got.append, qos_profile_sensor_data)
pi = n.create_publisher(Imu, '/imu', qos_profile_sensor_data); ps = n.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
def run(roll, pitch, secs, imu=True):
    got.clear(); end = time.time() + secs; k = 0
    while time.time() < end:
        if imu:
            m = Imu(); r, p = math.radians(roll), math.radians(pitch)
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = -math.sin(p) * 9.81, math.cos(p) * math.sin(r) * 9.81, math.cos(p) * math.cos(r) * 9.81
            pi.publish(m)
        k += 1
        if k % 10 == 0:
            s = LaserScan(); s.angle_min = -math.pi; s.angle_increment = 2 * math.pi / 244; s.range_min = 0.01; s.range_max = 64.0
            s.ranges = [3.0] * 244; s.ranges[122] = 0.5; ps.publish(s)
        rclpy.spin_once(n, timeout_sec=0.005); time.sleep(0.005)
    last = got[-1].ranges if got else []
    r = np.array(last)
    return len(got), int(np.isnan(r).sum()) if len(r) else None, (float(r[122]) if len(r) else None)
time.sleep(1.5)
print('평지   (받음, NaN, 정면 0.5m 빔)', run(-0.73, 0.2, 4))
print('앞숙임 5도', run(-0.73, 5.4, 6))
print('IMU 끊김 → 통과', run(0, 0, 2, imu=False))
