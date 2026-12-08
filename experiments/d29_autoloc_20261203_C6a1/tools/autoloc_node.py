#!/usr/bin/env python3
"""[Claude-06 2026-12-03 후보, 미배포] 정지 상태 자동 초기 위치 제안 노드.

/map + /scan + /odometry/filtered → /autoloc/result(JSON, latched). 로봇을 움직이지 않으며 속도·목표 명령을 내지 않는다.
publish_initialpose:=true 이고 '엄격' 조건에서 연속 CONSISTENT 스캔이 같은 UNIQUE 자세일 때만 /initialpose를 낸다.
/initialpose는 AMCL 초기값 제안일 뿐이며 임무 허용은 기존 localization_worker 확정 기준이 결정한다(이 노드는 바꾸지 않는다).
같은 자리의 반복 스캔은 독립 증거가 아니다(실기록에서 틀린 위치도 반복해서 UNIQUE였다)."""
import json, math, time
import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

from autoloc import Localizer, wrap

STRICT = dict(min_ratio=0.90, min_ray=0.85, margin=0.12)
CONSISTENT, STILL_S, STILL_V, STILL_W, ODOM_FRESH_S = 3, 2.0, 0.01, 0.02, 0.5


class AutoLoc(Node):
    def __init__(self):
        super().__init__('autoloc')
        self.publish_pose = self.declare_parameter('publish_initialpose', False).value
        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.loc = None; self.scans = []; self.moving_t = None; self.odom_t = None; self.busy = False; self.want = False
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 20)
        self.out = self.create_publisher(String, '/autoloc/result', latched)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.create_service(Trigger, '/autoloc/start', self.on_start)
        self.create_timer(0.5, self.step)

    def on_map(self, m):
        q = m.info.origin.orientation
        g = np.array(m.data, np.int8).reshape(m.info.height, m.info.width)
        self.loc = Localizer.from_occupancy(g, m.info.resolution, (m.info.origin.position.x, m.info.origin.position.y, 2 * math.atan2(q.z, q.w)),
                                            params=STRICT)

    def on_odom(self, m):
        now = time.monotonic(); t = m.twist.twist
        self.odom_t = now
        v = math.hypot(t.linear.x, t.linear.y)
        if not (math.isfinite(v) and math.isfinite(t.angular.z)) or v > STILL_V or abs(t.angular.z) > STILL_W or self.moving_t is None:
            self.moving_t = now; self.scans = []

    def on_scan(self, m):
        if self.want and not self.busy and self.still():
            self.scans.append(m); self.scans = self.scans[-CONSISTENT:]

    def still(self):
        now = time.monotonic()
        return self.odom_t is not None and now - self.odom_t < ODOM_FRESH_S and now - self.moving_t >= STILL_S

    def on_start(self, _req, res):
        self.want, self.scans = True, []
        res.success, res.message = True, 'localization requested (robot is not moved)'
        return res

    def emit(self, d):
        self.out.publish(String(data=json.dumps(d, ensure_ascii=False)))
        self.get_logger().info(json.dumps({k: d.get(k) for k in ('status', 'reason', 'published_initialpose')}, ensure_ascii=False))

    def step(self):
        if not self.want or self.busy or self.loc is None or len(self.scans) < CONSISTENT or not self.still():
            return
        self.busy = True
        t0 = self.moving_t; scans, self.scans = self.scans, []
        results = [self.loc.locate(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max) for s in scans]
        r = results[-1]
        same = all(x['status'] == 'UNIQUE' for x in results) and all(
            math.hypot(x['best']['x'] - r['best']['x'], x['best']['y'] - r['best']['y']) < 0.15 and abs(wrap(x['best']['yaw'] - r['best']['yaw'])) < math.radians(5) for x in results)
        status = 'UNIQUE' if same else (r['status'] if r['status'] != 'UNIQUE' else 'INCONSISTENT')
        out = dict(status=status, reason=r.get('reason'), best=r.get('best'), hypotheses=r.get('hypotheses'), published_initialpose=False)
        self.pending = (out, t0)
        # 계산하는 동안 쌓인 odom 콜백이 처리된 뒤에 '그동안 움직이지 않았는지' 다시 본다
        self.finish_timer = self.create_timer(0.3, self.finish)

    def finish(self):
        self.finish_timer.cancel(); out, t0 = self.pending
        if self.moving_t != t0 or not self.still():
            out.update(status='MOVED', reason='robot moved or odometry went stale during the search')
        elif out['status'] == 'UNIQUE' and self.publish_pose:
            b = out['best']; m = PoseWithCovarianceStamped(); m.header.frame_id = 'map'; m.header.stamp = self.get_clock().now().to_msg()
            m.pose.pose.position.x, m.pose.pose.position.y = b['x'], b['y']
            m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(b['yaw'] / 2), math.cos(b['yaw'] / 2)
            c = [0.0] * 36; c[0] = c[7] = 0.06; c[35] = 0.06; m.pose.covariance = c
            self.init_pub.publish(m); out['published_initialpose'] = True
        self.want = False; self.busy = False; self.emit(out)


def main():
    rclpy.init(); n = AutoLoc()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node(); rclpy.try_shutdown()


if __name__ == '__main__':
    main()
