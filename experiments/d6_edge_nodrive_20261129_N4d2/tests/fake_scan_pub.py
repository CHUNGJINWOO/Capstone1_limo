"""[시험 전용] 링크 기록 확인용 /scan 발행기(20 Hz, 30 s). 실제 센서가 아니다."""
import time
import rclpy
from sensor_msgs.msg import LaserScan
rclpy.init()
n = rclpy.create_node('d6_fake_scan')
p = n.create_publisher(LaserScan, '/scan', 10)
end = time.time() + 30
while time.time() < end and rclpy.ok():
    m = LaserScan(); m.header.frame_id = 'laser_link'; m.header.stamp = n.get_clock().now().to_msg(); m.ranges = [1.0] * 244
    p.publish(m); time.sleep(0.05)
n.destroy_node(); rclpy.try_shutdown()
