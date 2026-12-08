"""[시험 전용] raw_sensor_burst.sh 확인용 가짜 발행기: /camera/depth/image_raw(16UC1 640x400, 15 Hz)·camera_info·/scan(10 Hz), 20 s. 실제 센서가 아니다."""
import time, rclpy
from sensor_msgs.msg import Image, CameraInfo, LaserScan
rclpy.init(); n = rclpy.create_node('d6_fake_depth')
pi = n.create_publisher(Image, '/camera/depth/image_raw', 5); pc = n.create_publisher(CameraInfo, '/camera/depth/camera_info', 5); ps = n.create_publisher(LaserScan, '/scan', 10)
img = Image(height=400, width=640, encoding='16UC1', step=1280, data=bytes(640 * 400 * 2)); end = time.time() + 20; k = 0
while time.time() < end:
    st = n.get_clock().now().to_msg(); img.header.stamp = st; pi.publish(img); pc.publish(CameraInfo(header=img.header, width=640, height=400))
    if k % 3 == 0:
        s = LaserScan(); s.header.stamp = st; s.ranges = [1.0] * 244; ps.publish(s)
    k += 1; time.sleep(1 / 15)
n.destroy_node(); rclpy.try_shutdown()
