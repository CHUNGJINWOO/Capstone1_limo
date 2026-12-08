"""Central 쪽에서 Edge Gate heartbeat가 6 s 안에 보이는지 확인(SEEN/NO). central_net enclave(구독 권한)로 실행한다."""
import time

import rclpy
from limo_dist_msgs.msg import EdgeHeartbeat
from rclpy.qos import QoSProfile, ReliabilityPolicy

rclpy.init()
n = rclpy.create_node('d5_hb_probe', start_parameter_services=False, enable_rosout=False)
got = []
n.create_subscription(EdgeHeartbeat, '/edge/heartbeat', lambda m: got.append(1), QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
end = time.time() + 6
while not got and time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.05)
print('SEEN' if got else 'NO')
