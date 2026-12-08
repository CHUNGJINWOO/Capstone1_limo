"""[추정기 비교·실차 기록] 같은 실차 /scan에 기존(점-점)과 후보(점-선)를 돌려 바퀴 /odom과 비교한다(rosbag 읽기 전용).

지표: 바퀴가 움직일 때(|vx|≥0.06) LiDAR/바퀴 속도비와 'LiDAR<0.025' 비율·1.5 s 지속 건수, 바퀴가 멈췄을 때(|vx|<0.005, |wz|<0.01)
      '>=0.025' 비율(정지를 이동으로 보는 쪽 = 안전에 불리), 스캔당 계산 시간.
한계: 바퀴 odom은 참값이 아니다(미끄러짐). 스캔 간격이 0.3 s를 넘는 구간은 속도 판정에서 뺀다.
"""
import math
import sys
import time

import numpy as np
import rclpy
import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'candidate/estimator'))
from limo_capstone.lidar_scan_matcher_odom_node import LidarScanMatcherOdomNode  # noqa: E402
from lidar_odom_pl_node import PointToLineOdomNode  # noqa: E402


def load(path):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/scan', '/odom']))
    scans, wheel = [], []
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic == '/scan':
            scans.append(deserialize_message(data, LaserScan))
        else:
            m = deserialize_message(data, Odometry)
            wheel.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.twist.twist.linear.x, m.twist.twist.angular.z))
    return scans, sorted(wheel)


def main(paths):
    rclpy.init()
    for path in paths:
        name = '/'.join(path.rstrip('/').split('/')[-2:])[-48:]
        try:
            scans, wheel = load(path)
        except RuntimeError as exc:
            print(name, 'OPEN_FAILED', str(exc)[:50])
            continue
        if len(scans) < 100 or len(wheel) < 100:
            print(name, 'INCONCLUSIVE scans %d odom %d' % (len(scans), len(wheel)))
            continue
        wt = np.array([w[0] for w in wheel])
        for label, cls in (('p2p', LidarScanMatcherOdomNode), ('p2l', PointToLineOdomNode)):
            node = cls()
            est = []
            node.pub_odom.publish = lambda m: est.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                                                          m.pose.pose.position.x, m.pose.pose.position.y))
            cpu = 0.0
            for s in scans:
                t0 = time.perf_counter()
                node.on_scan(s)
                cpu += time.perf_counter() - t0
            node.destroy_node()
            ratios, mov_low, mov, stop_high, stop, start, latch = [], 0, 0, 0, 0, None, 0
            for i in range(2, len(est)):
                t, dt = est[i][0], est[i][0] - est[i - 2][0]
                j = int(np.searchsorted(wt, t))
                if not (0.0 < dt <= 0.45) or j >= len(wheel) or abs(wt[min(j, len(wheel) - 1)] - t) > 0.3:
                    start = None
                    continue
                v, w = wheel[j][1], wheel[j][2]
                sp = math.dist(est[i - 2][1:], est[i][1:]) / dt
                if abs(v) >= 0.06:
                    mov += 1
                    ratios.append(sp / abs(v))
                    mov_low += sp < 0.025
                    if sp < 0.025:
                        start = t if start is None else start
                        if t - start >= 1.5:
                            latch += 1
                            start = float('inf')
                    else:
                        start = None
                else:
                    start = None
                    if abs(v) < 0.005 and abs(w) < 0.01:
                        stop += 1
                        stop_high += sp >= 0.025
            print('%-48s %s | 이동 n=%4d 비 p10 %.2f p50 %.2f <.025 %.1f%% 래치조건 %d | 정지 n=%4d >=.025 %.1f%% | %.1f ms/scan'
                  % (name, label, mov, np.percentile(ratios, 10) if ratios else float('nan'),
                     np.median(ratios) if ratios else float('nan'), 100 * mov_low / max(mov, 1), latch, stop,
                     100 * stop_high / max(stop, 1), 1000 * cpu / len(scans)), flush=True)
    rclpy.shutdown()


if __name__ == '__main__':
    main(sys.argv[1:])
