#!/usr/bin/env python3
"""/scan + /imu → /scan_leveled. 기울었을 때 바닥을 맞았을 빔만 NaN 으로 바꿔 다시 낸다(12-05 단차 대응 후보).

학습 메모
  * AMCL·비용지도·위치 감시만 /scan_leveled 를 읽는다. 충돌 감시(collision_monitor)와 Safety Gate 는 원본 /scan 을 그대로 읽는다.
  * IMU 가 0.5 초 넘게 없으면 아무것도 지우지 않고 원본을 그대로 넘긴다(필터 고장이 '장애물 삭제'가 되지 않게).
  * 이 노드가 죽으면 /scan_leveled 가 끊기고 위치 감시가 정합률을 잃어 DEGRADED 가 된다(주행 취소 쪽으로 실패).
  * 속도 명령은 어떤 것도 발행하지 않는다.
"""
import math
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan

sys.path.insert(0, str(Path(__file__).resolve().parent))
from tilt_scan_filter import UpEstimator, floor_mask  # noqa: E402

# 평지 정지 때의 가속도 방향(12-05 16:18~16:26 정지 기록: roll -0.73°, pitch +0.20°). IMU 장착 오차 보정값이다.
_r, _p = math.radians(-0.73), math.radians(0.20)
LEVEL = np.array([-math.sin(_p), math.cos(_p) * math.sin(_r), math.cos(_p) * math.cos(_r)])
IMU_STALE_S = 0.5


class TiltFilter(Node):
    def __init__(self):
        super().__init__('tilt_scan_filter')
        self.est = UpEstimator()
        self.imu_t = None
        self.n = self.filtered = self.removed = self.stale = 0
        self.max_tilt = 0.0
        self.pub = self.create_publisher(LaserScan, '/scan_leveled', 10)
        self.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_timer(5.0, self.report)

    def on_imu(self, m):
        a, g = m.linear_acceleration, m.angular_velocity
        self.imu_t = time.monotonic()
        self.est.update(self.imu_t, (a.x, a.y, a.z), (g.x, g.y, g.z))

    def on_scan(self, m):
        self.n += 1
        if self.imu_t is None or time.monotonic() - self.imu_t > IMU_STALE_S or self.est.u is None:
            self.stale += 1                      # 원본 그대로 통과
        else:
            u = self.est.u
            self.max_tilt = max(self.max_tilt, math.degrees(math.asin(min(1.0, math.hypot(u[0] - LEVEL[0], u[1] - LEVEL[1])))))
            mask = floor_mask(m.ranges, m.angle_min, m.angle_increment, u, LEVEL)
            if mask.any():
                r = np.array(m.ranges, dtype=np.float32)
                r[mask] = np.nan
                m.ranges = r.tolist()
                self.filtered += 1
                self.removed += int(mask.sum())
        self.pub.publish(m)

    def report(self):
        self.get_logger().info(f'TILT_FILTER scans={self.n} filtered={self.filtered} removed_beams={self.removed} '
                               f'passthrough_no_imu={self.stale} max_tilt_deg={self.max_tilt:.1f}')
        self.n = self.filtered = self.removed = self.stale = 0
        self.max_tilt = 0.0


def main():
    rclpy.init()
    node = TiltFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
