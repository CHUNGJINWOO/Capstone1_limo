"""[LiDAR odom 퇴화 재현] 실제 추정 노드(lidar_scan_matcher_odom_node)에 합성 스캔을 넣어, 환경 형상에 따라 직진 속도가 얼마나 보이는지 잰다.

로봇은 x 방향 0.14 m/s, 10 Hz, ±110° 244광선(실차 /scan과 같은 범위), 거리 잡음 표준편차 5 mm.
환경: 'room' 닫힌 방(양성 대조), 'corridor' 끝이 보이지 않는 평행 벽, 'corridor_posts' 평행 벽 + 1.5 m 간격의 돌출 기둥.
한계: 합성 형상이며 실제 센서 특성(유리·결측·왜곡)은 없다. ROS 통신 없이 콜백을 직접 부른다.
"""
import math

import numpy as np
import rclpy
from sensor_msgs.msg import LaserScan

from limo_capstone.lidar_scan_matcher_odom_node import LidarScanMatcherOdomNode

ANG = np.linspace(math.radians(-110), math.radians(110), 244)


def segments(kind):
    walls = [((-30, 0.9), (60, 0.9)), ((-30, -0.9), (60, -0.9))]
    if kind == 'room':
        return [((-1.5, 1.5), (4.5, 1.5)), ((4.5, 1.5), (4.5, -1.5)), ((4.5, -1.5), (-1.5, -1.5)), ((-1.5, -1.5), (-1.5, 1.5)),
                ((2.0, 1.5), (2.0, 1.1)), ((3.0, -1.5), (3.0, -1.0))]
    if kind == 'corridor_posts':
        for x in np.arange(0.0, 12.0, 1.5):
            for side in (0.9, -0.9):
                y = side - math.copysign(0.2, side)
                walls += [((x, side), (x, y)), ((x, y), (x + 0.2, y)), ((x + 0.2, y), (x + 0.2, side))]
    return walls


def cast(x, segs):
    out = np.full(ANG.size, np.inf)
    d = np.stack([np.cos(ANG), np.sin(ANG)], 1)
    o = np.array([x + 0.103, 0.0])
    for a, b in segs:
        a, e = np.array(a, float), np.array(b, float) - np.array(a, float)
        den = d[:, 0] * e[1] - d[:, 1] * e[0]
        with np.errstate(divide='ignore', invalid='ignore'):
            t = ((a - o)[0] * e[1] - (a - o)[1] * e[0]) / den
            u = ((a - o)[0] * d[:, 1] - (a - o)[1] * d[:, 0]) / den
        hit = (np.abs(den) > 1e-9) & (t > 0) & (u >= 0) & (u <= 1)
        out[hit] = np.minimum(out[hit], t[hit])
    return out


rclpy.init()
for kind in ('room', 'corridor', 'corridor_posts'):
    for seed in (1, 2, 3):
        rng = np.random.default_rng(seed)
        node = LidarScanMatcherOdomNode()
        poses = []
        node.pub_odom.publish = lambda m: poses.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x,
                                                         m.pose.pose.position.y))
        segs = segments(kind)
        for k in range(120 if kind != 'room' else 150):
            s = LaserScan(angle_min=float(ANG[0]), angle_max=float(ANG[-1]), angle_increment=float(ANG[1] - ANG[0]),
                          range_min=0.1, range_max=12.0)
            s.header.stamp.sec, s.header.stamp.nanosec = 100 + k // 10, (k % 10) * 100_000_000
            r = cast(0.014 * k, segs) + rng.normal(0, 0.005, ANG.size)
            s.ranges = np.where(np.isfinite(r) & (r < 12.0), r, 0.0).astype(float).tolist()
            node.on_scan(s)
        sp = [math.dist(poses[i - 2][1:], poses[i][1:]) / (poses[i][0] - poses[i - 2][0]) for i in range(12, len(poses))]
        run = longest = 0
        for v in sp:
            run = run + 1 if v < 0.025 else 0
            longest = max(longest, run)
        truth = 0.014 * (len(poses) - 1)
        print('%-15s seed %d  추정 이동 %.3f m / 참 %.3f m (%.0f %%) | 속도 중앙값 %.3f | <0.025 비율 %.0f %% | 최장 지속 %.1f s'
              % (kind, seed, poses[-1][1], truth, 100 * poses[-1][1] / truth, np.median(sp),
                 100 * np.mean(np.array(sp) < 0.025), longest / 10))
        node.destroy_node()
rclpy.shutdown()
