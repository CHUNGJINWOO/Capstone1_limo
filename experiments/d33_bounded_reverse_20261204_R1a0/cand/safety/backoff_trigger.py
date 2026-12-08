#!/usr/bin/env python3
"""[d33 후보, 미배포] 막힘 감지 → 최종 관문에 제한 후진을 한 번 요청한다.

학습 메모
  * 이 노드는 속도를 내지 않는다. `/safety/backoff` 서비스를 부를 뿐이고, 허락·거리·시간·취소는 모두 safety_core 가 정한다.
  * 막힘 = '조종기(Nav2)는 계속 움직이려 하는데 바퀴 odom 은 가만히' 인 상태가 STUCK_S 이상. 12-04 2층에서 PolygonStop 이
    모든 명령을 0 으로 만든 모습이 이것이다. 목표가 없어 가만히 있는 것은 막힘이 아니다.
  * 입력이 낡았거나 안전 상태가 NORMAL 이 아니면 요청하지 않는다. 거절당하면 RETRY_S 동안 다시 묻지 않는다.
"""
import json
import math
import time

STUCK_S, WANT_FRESH_S, ODOM_FRESH_S, STATUS_FRESH_S, RETRY_S = 8.0, 3.0, 0.5, 1.0, 10.0
WANT_V, WANT_W, STILL_V, STILL_W = 0.02, 0.05, 0.01, 0.03


class StuckDetector:
    """시간(단조 초)은 호출자가 넘긴다. ROS 없이 시험한다."""

    def __init__(self):
        self.want_t = None; self.odom_t = None; self.status_t = None; self.normal = False
        self.since = None; self.asked_t = None

    def command(self, now, v, w):
        if math.isfinite(v) and math.isfinite(w) and (abs(v) > WANT_V or abs(w) > WANT_W):
            self.want_t = now

    def odom(self, now, v, w):
        self.odom_t = now
        if not (math.isfinite(v) and math.isfinite(w)) or abs(v) > STILL_V or abs(w) > STILL_W:
            self.since = None                    # 움직였다(또는 알 수 없다): 막힘 시간을 처음부터

    def status(self, now, state):
        self.status_t, self.normal = now, state == 'NORMAL'

    def should_ask(self, now):
        wanting = self.want_t is not None and now - self.want_t <= WANT_FRESH_S
        known = (self.odom_t is not None and now - self.odom_t <= ODOM_FRESH_S
                 and self.status_t is not None and now - self.status_t <= STATUS_FRESH_S and self.normal)
        if not (wanting and known):
            self.since = None
            return False
        if self.since is None:
            self.since = now
        if now - self.since < STUCK_S or (self.asked_t is not None and now - self.asked_t < RETRY_S):
            return False
        self.asked_t, self.since = now, None
        return True


def main():
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    rclpy.init()
    node = Node('light_backoff_trigger')
    d = StuckDetector()
    now = time.monotonic

    def on_status(m):
        try:
            state = json.loads(m.data).get('state')
        except (ValueError, AttributeError):
            state = None
        d.status(now(), state)

    node.create_subscription(Twist, node.declare_parameter('want_topic', '/cmd_vel_nav').value,
                             lambda m: d.command(now(), m.linear.x, m.angular.z), 5)
    node.create_subscription(Odometry, node.declare_parameter('odom_topic', '/odom').value,
                             lambda m: d.odom(now(), m.twist.twist.linear.x, m.twist.twist.angular.z), qos_profile_sensor_data)
    node.create_subscription(String, '/safety/status', on_status, 5)
    client = node.create_client(Trigger, '/safety/backoff')

    def done(f):
        r = f.result()
        node.get_logger().warning('막힘 → 후진 요청 결과: %s %s' % (getattr(r, 'success', None), getattr(r, 'message', '')))

    def tick():
        if d.should_ask(now()):
            if client.service_is_ready():
                client.call_async(Trigger.Request()).add_done_callback(done)
            else:
                node.get_logger().error('/safety/backoff 서비스 없음')

    node.create_timer(0.2, tick)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
