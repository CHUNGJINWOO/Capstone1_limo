"""별도 DDS 참가자에서 Central의 예상 Depth 점군 전달을 확인한다."""
import json
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

from central_core import stamp_ns


class Delivery(Node):
    def __init__(self):
        super().__init__('d3_depth_delivery')
        self.started = time.monotonic()
        self.received_at = None
        self.stamp = 0
        self.reason = None
        self.pub = self.create_publisher(String, '/d3/central/depth_delivery',
                                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(PointCloud2, '/camera/depth/points', self.receive, qos_profile_sensor_data)
        self.create_timer(0.2, self.check)

    def receive(self, msg):
        # 실제 DDS의 수신과 단조 stamp를 확인한다. 콜백은 점군을 복사하거나 투영하지 않는다.
        stamp = stamp_ns(msg.header)
        if ((msg.width, msg.height, msg.point_step, msg.row_step, len(msg.data))
                == (640, 400, 16, 10240, 4096000) and msg.header.frame_id and stamp > self.stamp):
            self.stamp = stamp
            self.received_at = time.monotonic()

    def check(self):
        now = time.monotonic()
        if self.received_at is None:
            if now - self.started > 8.0:  # 프로세스 발견·센서 기동 유예. Edge safety timeout은 그대로 둔다.
                self.reason = 'DEPTH_DELIVERY_STARTUP_TIMEOUT'
        elif now - self.received_at > 1.25:
            self.reason = 'DEPTH_DELIVERY_STALE'
        self.pub.publish(String(data=json.dumps({'ready': self.received_at is not None and self.reason is None,
                                                'reason': self.reason or ('WAIT_DEPTH' if self.received_at is None else None),
                                                'last_stamp_ns': self.stamp, 'drive_authority': False})))
        if self.reason:
            self.get_logger().error(self.reason)


def main():
    rclpy.init()
    node = Delivery()
    try:
        while rclpy.ok() and node.reason is None:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 3 if node.reason else 0


if __name__ == '__main__':
    raise SystemExit(main())
