import sys, time, numpy as np, rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
role = sys.argv[1]
rclpy.init(); n = rclpy.create_node('fc_' + role)
q = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
if role == 'pub':
    p = n.create_publisher(CompressedImage, '/camera/depth/ldc', q); m = CompressedImage(data=bytes(55000))
    time.sleep(3)
    for i in range(40):
        m.header.stamp = n.get_clock().now().to_msg(); p.publish(m); time.sleep(0.2)
    time.sleep(1)
else:
    L = []
    n.create_subscription(CompressedImage, '/camera/depth/ldc', lambda m: L.append((n.get_clock().now().nanoseconds - (m.header.stamp.sec * 10**9 + m.header.stamp.nanosec)) / 1e6), q)
    end = time.time() + 13
    while time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
    print('received %d delivery_ms p50 %.1f max %.1f' % (len(L), np.median(L) if L else -1, max(L) if L else -1))
n.destroy_node(); rclpy.shutdown()
