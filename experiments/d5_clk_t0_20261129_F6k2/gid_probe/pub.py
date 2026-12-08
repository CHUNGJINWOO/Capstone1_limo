"""확인용 발행자: 본문 '<tag>:<순번>'을 0.2 s마다 보낸다. 사용: pub.py <tag> <지속 초>. 노드 이름은 tag로 구분한다."""
import sys
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

tag, seconds = sys.argv[1], float(sys.argv[2])
rclpy.init()
node = rclpy.create_node('gid_probe_pub_' + tag, start_parameter_services=False, enable_rosout=False)
pub = node.create_publisher(String, '/gid_probe/health', QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE))
seq, end = 0, time.monotonic() + seconds
while time.monotonic() < end:
    seq += 1
    pub.publish(String(data='%s:%d' % (tag, seq)))
    print('sent %s:%d matched=%d' % (tag, seq, pub.get_subscription_count()), flush=True)
    rclpy.spin_once(node, timeout_sec=0.0)
    time.sleep(0.2)
node.destroy_node()
rclpy.try_shutdown()
