"""[12-01 조사] 실차 기록에서 바퀴 odom·IMU·LiDAR odom이 서로 무엇을 말해 줄 수 있는지 잰다(rosbag 읽기 전용).

1 s 창(겹치지 않음)마다 바퀴가 정지/전진인지로 나눠 본다.
  LiDAR: 순이동, 경로 길이(표본 간 이동 합), 직진성 = 순이동/경로 길이      ← 단기 속도와 장기 이동량의 차이
  바퀴 : 이동량(∫|vx|)
  IMU  : 가속도 크기의 표준편차(진동), 자이로 z 평균과 바퀴 wz의 차, orientation의 roll·pitch 최대 절댓값
학습 메모: 바퀴·IMU 값은 참값이 아니다. 여기서 보는 것은 '신호가 상태에 따라 달라지는가'이며 걸림 판정 성능이 아니다
(바퀴가 헛도는 실제 걸림 기록이 없다).
사용: python3 -s -B sensor_paths.py <bag> ...
"""
import math
import sys

import numpy as np
import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu


def load(path):
    types = {'/odom': Odometry, '/odometry/lidar_odom': Odometry, '/imu': Imu}
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    d = {k: [] for k in types}
    while r.has_next():
        topic, raw, _ = r.read_next()
        d[topic].append(deserialize_message(raw, types[topic]))
    return d


def main(paths):
    rows = {'정지': [], '전진': []}
    tilt, odom_cov = 0.0, set()
    stamp = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    for path in paths:
        try:
            d = load(path)
        except RuntimeError as exc:
            print('OPEN_FAILED', path, str(exc)[:40])
            continue
        if min(len(v) for v in d.values()) < 100:
            print('NO_DATA', path, {k: len(v) for k, v in d.items()})
            continue
        w = np.array(sorted((stamp(m), m.twist.twist.linear.x, m.twist.twist.angular.z) for m in d['/odom']))
        lid = np.array(sorted((stamp(m), m.pose.pose.position.x, m.pose.pose.position.y) for m in d['/odometry/lidar_odom']))
        imu = np.array(sorted((stamp(m), math.hypot(math.hypot(m.linear_acceleration.x, m.linear_acceleration.y), m.linear_acceleration.z),
                               m.angular_velocity.z, m.orientation.x, m.orientation.y) for m in d['/imu']))
        odom_cov |= {tuple(round(c, 4) for c in (m.pose.covariance[0], m.pose.covariance[35])) for m in d['/odometry/lidar_odom'][::500]}
        tilt = max(tilt, float(np.abs(imu[:, 3:5]).max()))
        t = lid[0, 0]
        while t + 1.0 < lid[-1, 0]:
            pick = lambda a: a[np.searchsorted(a[:, 0], t):np.searchsorted(a[:, 0], t + 1.0)]
            L, W, I = pick(lid), pick(w), pick(imu)
            t += 1.0
            if len(L) < 9 or len(W) < 20 or len(I) < 40:
                continue
            v = W[:, 1]
            state = '정지' if np.all(np.abs(v) < 0.005) and np.all(np.abs(W[:, 2]) < 0.01) else '전진' if np.all(np.abs(v) >= 0.06) else None
            if state is None:
                continue
            step = np.hypot(np.diff(L[:, 1]), np.diff(L[:, 2]))
            net = math.hypot(L[-1, 1] - L[0, 1], L[-1, 2] - L[0, 2])
            span = L[-1, 0] - L[0, 0]
            rows[state].append((net / span, step.sum() / span, net / max(step.sum(), 1e-9), float(np.mean(np.abs(v))),
                                float(np.std(I[:, 1])), float(np.mean(I[:, 2]) - np.mean(W[:, 2]))))
        print('done', path[-48:], flush=True)
    names = ('LiDAR 순이동 속도[m/s]', 'LiDAR 경로 길이 속도[m/s]', '직진성(순/경로)', '바퀴 속도[m/s]', 'IMU 가속도 표준편차', '자이로−바퀴 wz[rad/s]')
    for state, r in rows.items():
        r = np.array(r)
        print('\n== 바퀴 %s: 1 s 창 %d개' % (state, len(r)))
        for i, n in enumerate(names):
            if len(r):
                print('  %-24s p05 %8.4f | p50 %8.4f | p95 %8.4f' % (n, *np.percentile(r[:, i], [5, 50, 95])))
    if all(rows.values()):
        for i in (0, 2, 4):
            a, b = np.array(rows['정지'])[:, i], np.array(rows['전진'])[:, i]
            thr = np.linspace(min(a.min(), b.min()), max(a.max(), b.max()), 2000)
            err = [(np.mean(a >= x) + np.mean(b < x)) / 2 for x in thr]
            k = int(np.argmin(err))
            print('분리도 %-24s 최선 단일 문턱 %.4f에서 평균 오분류 %.1f%% (같은 자료에서 고른 값, 낙관적)' % (names[i], thr[k], 100 * err[k]))
    print('IMU orientation x·y 최대 절댓값', tilt, '| LiDAR odom 공분산(xx, yawyaw) 종류', odom_cov)


if __name__ == '__main__':
    main(sys.argv[1:])
