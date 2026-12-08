"""[12-01 추가 조사] 추정기의 잘라내기 비율(trim_percentile)을 바꾸면 실차 /scan에서 어떻게 되는가. 판정 노드는 바꾸지 않는다.

배포 판 점-점 추정기를 기록된 /scan에 다시 돌린다(rosbag 읽기 전용). 값은 합성 비교에서 정한 85(배포)·95·99.9(끔)로 고정.
지표(속도는 두 방식: 현재 3표본 / 0.8 s 창 최소)
  정지: 서 있는 표본의 >=0.025 비율, 5 s 미감지 비율, 누적 순이동
  이동: LiDAR/바퀴 속도비 중앙값·p10, 0.025 미만 비율, 1.5 s 지속 횟수
  잔차: 마지막 반복의 대응점 거리 중앙값(퇴화 판단에 쓸 수 있는지 보기 위함)
사용: python3 -s -B trim_real.py <d15 stall_window> <배포 판 소스> <bag> ...
"""
import math
import sys
from pathlib import Path

import numpy as np
import rclpy
import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan

sys.path.insert(0, sys.argv[1])
sys.path.insert(0, str(Path(sys.argv[1]).resolve().parent / 'field'))
sys.path.insert(0, sys.argv[2])
import eval_window as E  # noqa: E402
from limo_capstone import lidar_scan_matcher_odom_node as M  # noqa: E402

TRIMS = (85.0, 95.0, 99.9)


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
    store = {t: {'still': [], 'moving': []} for t in TRIMS}
    cpu = {t: [] for t in TRIMS}
    for path in paths:
        try:
            scans, wheel = load(path)
        except RuntimeError as exc:
            print('OPEN_FAILED', path, str(exc)[:50])
            continue
        if len(scans) < 100 or len(wheel) < 100:
            print('NO_DATA', path)
            continue
        scans = scans[:4000]                      # 긴 정지 기록이 합계를 지배하지 않게 기록당 앞 400 s
        for trim in TRIMS:
            node = M.LidarScanMatcherOdomNode()
            node.trim_pct = trim
            track = []
            node.pub_odom.publish = lambda m: track.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                                                           m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x))
            node.pub_lat.publish = lambda m: cpu[trim].append(m.data[0])
            for s in scans:
                node.on_scan(s)
            node.destroy_node()
            store[trim]['still'].append((track, E.wheel_mask(track, wheel, lambda v, w: abs(v) < 0.005 and abs(w) < 0.01)))
            store[trim]['moving'].append((track, E.wheel_mask(track, wheel, lambda v, w: abs(v) >= 0.06)))
            if trim == TRIMS[0]:
                wt = np.array([w[0] for w in wheel])
        # 이동 속도비
        for trim in TRIMS:
            track, mask = store[trim]['moving'][-1]
            sp = E.speeds(track, None)
            ratios = store[trim].setdefault('ratio', [])
            for i, (t, v) in enumerate(sp):
                if mask[i]:
                    k = min(int(np.searchsorted(wt, t)), len(wheel) - 1)
                    ratios.append(v / abs(wheel[k][1]) if abs(wheel[k][1]) > 1e-3 else 0.0)
        print('done', path[-50:], len(scans), flush=True)
    keep = E.WINDOWS
    E.WINDOWS = (None, ('min', 0.8))
    for trim in TRIMS:
        print('\n== trim %.1f%s | ICP 계산 p50 %.1f ms, p95 %.1f ms' % (trim, ' (배포)' if trim == 85 else '', np.median(cpu[trim]), np.percentile(cpu[trim], 95)))
        for w, n, high, k, miss, d in E.static_stats(store[trim]['still']):
            print('  정지 %-14s 표본 %6d | >=0.025 %5.1f%% | 5 s 미감지 %5.1f%% | 지연 p50 %.2f' % ('현재' if w is None else '최소(현재,0.8)', n, 100 * high, 100 * miss, d[0]))
        drift = [math.dist(t[0][1:3], t[-1][1:3]) for t, m in store[trim]['still'] if m and np.mean(m) > 0.99]
        print('  전 구간 정지 기록 %d개의 순이동[m]: %s' % (len(drift), ' '.join('%.3f' % d for d in drift)))
        for w, n, low, events, longest in E.moving_stats(store[trim]['moving']):
            print('  이동 %-14s 표본 %6d | <0.025 %5.1f%% | 1.5 s 지속 %d | 최장 %.2f s' % ('현재' if w is None else '최소(현재,0.8)', n, 100 * low, events, longest))
        r = np.array(store[trim].get('ratio', [0.0]))
        print('  이동 LiDAR/바퀴 속도비 p10 %.2f p50 %.2f p90 %.2f (n=%d)' % (np.percentile(r, 10), np.median(r), np.percentile(r, 90), len(r)))
    E.WINDOWS = keep
    rclpy.shutdown()


if __name__ == '__main__':
    main(sys.argv[3:])
