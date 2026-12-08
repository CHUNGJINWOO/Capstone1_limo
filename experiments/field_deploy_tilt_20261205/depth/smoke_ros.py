"""격리 ROS 시험(도메인 77): 패치한 깊이 노드 + 필터 노드에 합성 IMU·깊이 영상을 넣고 원본/보정 점 수를 비교한다. 로봇과 무관."""
import math, sys, time
from pathlib import Path
import numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan, PointCloud2
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster
sys.path.insert(0, str(Path(__file__).parent))
import test_depth_tilt as S
rclpy.init(); n = rclpy.create_node('smoke'); got = {}
for t in ('/depth_obstacles/points', '/depth_obstacles/points_leveled', '/depth_obstacles/clearing_points_leveled'):
    n.create_subscription(PointCloud2, t, lambda m, t=t: got.__setitem__(t, m.width), 10)
pi = n.create_publisher(Imu, '/imu', qos_profile_sensor_data); ps = n.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
pim = n.create_publisher(Image, '/camera/depth/image_raw', qos_profile_sensor_data); pci = n.create_publisher(CameraInfo, '/camera/depth/camera_info', qos_profile_sensor_data)
b = StaticTransformBroadcaster(n); tf = TransformStamped(); tf.header.frame_id = 'base_footprint'; tf.child_frame_id = 'cam_opt'
tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = map(float, S.cam)
tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = -0.5, 0.5, -0.5, 0.5
b.sendTransform(tf)
def run(pitch, secs, imu=True):
    z, _ = S.scene(pitch, 0); mm = (z * 1000).astype(np.uint16); got.clear(); end = time.time() + secs; k = 0
    p = math.radians(pitch + 0.20); r = math.radians(-0.73)   # 장착 오차(LEVEL)를 더한 가속도
    while time.time() < end:
        k += 1
        if imu:
            m = Imu(); m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = -math.sin(p) * 9.81, math.cos(p) * math.sin(r) * 9.81, math.cos(p) * math.cos(r) * 9.81; pi.publish(m)
        if k % 12 == 0:
            now = n.get_clock().now().to_msg()
            i = CameraInfo(); i.header.stamp = now; i.header.frame_id = 'cam_opt'; i.width, i.height = S.W, S.H; i.k = [S.FX, 0., S.W / 2, 0., S.FX, S.H / 2, 0., 0., 1.]; pci.publish(i)
            d = Image(); d.header.stamp = now; d.header.frame_id = 'cam_opt'; d.width, d.height, d.encoding, d.step = S.W, S.H, '16UC1', S.W * 2; d.data = mm.tobytes(); pim.publish(d)
        end2 = time.time() + 0.01
        while time.time() < end2: rclpy.spin_once(n, timeout_sec=0.002)
    return got.get('/depth_obstacles/points'), got.get('/depth_obstacles/points_leveled'), got.get('/depth_obstacles/clearing_points_leveled')
time.sleep(2)
print('평지         (원본, 보정, 보정지우기)', run(0, 6))
print('앞숙임 5도   ', run(5, 6))
print('IMU 끊김(5도)', run(5, 4, imu=False))
