"""[시험 전용] 장치 안 대용량 영상 통신 시험 발행기: depth 640x400 16UC1(512 KB)·color 640x480 rgb8(922 KB), 각 30 Hz, N초. 실제 센서가 아니다.
   센서 드라이버와 같은 SensorDataQoS(best_effort) 대신 reliable로 보낸다(astra 기본 QoS는 설치본마다 다를 수 있어 여기서는 rosbag 기본과 맞춘다)."""
import sys, time, rclpy
from sensor_msgs.msg import Image
rclpy.init(); n = rclpy.create_node('d6_big_pub'); dur = float(sys.argv[1])
pd = n.create_publisher(Image, '/camera/depth/image_raw', 5); pc = n.create_publisher(Image, '/camera/color/image_raw', 5)
d = Image(height=400, width=640, encoding='16UC1', step=1280, data=bytes(640 * 400 * 2))
c = Image(height=480, width=640, encoding='rgb8', step=1920, data=bytes(640 * 480 * 3))
end = time.time() + dur; k = 0; nxt = time.time()
while time.time() < end:
    st = n.get_clock().now().to_msg(); d.header.stamp = st; c.header.stamp = st; pd.publish(d); pc.publish(c); k += 1
    nxt += 1 / 30; time.sleep(max(0.0, nxt - time.time()))
print('published', k, flush=True); n.destroy_node(); rclpy.try_shutdown()
