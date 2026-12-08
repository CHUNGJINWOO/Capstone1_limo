#!/usr/bin/env python3
"""[12-01] 정지 기록으로 "이 장소에서 STALL 판정이 얼마나 믿을 만한가"를 계산한다. rosbag 읽기 전용, ROS 노드·모터 없음.

사용(노트북, ROS Humble source 뒤): python3 -s -B stall_site_check.py <rosbag 폴더> [...] [--assume-stationary]
입력: /odometry/lidar_odom(필수), /scan, /odom(바퀴; 없으면 --assume-stationary를 줘야 판정한다)

출력
- 미감지 쪽(안전에 불리): 로봇이 서 있는 구간에서 STALL 노드와 같은 방식(최근 3개 위치)으로 LiDAR 속도를 다시 계산한다.
  `>=0.025` 표본 비율, 그리고 "걸림이 시작됐다고 가정한 모든 시각"에서 0.025 미만이 1.5 s 이어지기까지의 지연과 5 s 안에 못 이어지는 비율.
- 오탐 쪽(참고): /scan 점의 법선 분포. `전방 정보 비율`이 0에 가까우면 앞뒤 이동을 LiDAR가 보기 어렵다(평행 벽).
학습 메모: 서 있는 로봇의 기록은 "바퀴가 헛도는 걸림"과 같지 않다(진동이 없다). 그래서 PASS를 내지 않고 값만 보고한다.
"""
import argparse
import json
import math
import sys

import numpy as np

STALL_SPEED, CONFIRM_S, HORIZON_S = 0.025, 1.5, 5.0      # stall_detector_node 기본값(바꾸지 않고 읽기만 한다)


def lidar_speeds(samples):
    """samples: [(t, x, y, vx)] → [(t, speed)]. 노드의 lidar_hist(maxlen=3) 계산과 같다."""
    out = []
    for i in range(len(samples)):
        t1, x1, y1, vx = samples[i]
        t0, x0, y0, _ = samples[max(0, i - 2)]
        dt = t1 - t0
        out.append((t1, math.hypot(x1 - x0, y1 - y0) / dt if i and dt > 0.04 else abs(vx)))
    return out


def detection_delays(speeds, max_gap=0.45):
    """각 시작 표본에서 '미만'이 CONFIRM_S 동안 이어지는 첫 시각까지의 지연[s]. HORIZON_S 안에 없으면 None.

    HORIZON_S 만큼의 뒤 자료가 없거나 중간에 max_gap보다 큰 공백이 있는 시작점은 세지 않는다."""
    out = []
    for i, (start, _) in enumerate(speeds):
        run_from, found, complete = None, None, False
        for j in range(i, len(speeds)):
            t, v = speeds[j]
            if j > i and t - speeds[j - 1][0] > max_gap:
                break
            if v < STALL_SPEED:
                run_from = t if run_from is None else run_from
                if t - run_from >= CONFIRM_S:
                    found = t - start
                    break
            else:
                run_from = None
            if t - start >= HORIZON_S:
                complete = True
                break
        if found is not None and found <= HORIZON_S:
            out.append(found)
        elif found is not None or complete:
            out.append(None)
    return out


def forward_information(ranges, angle_min, angle_increment, range_min, range_max, half=4, max_step=0.30):
    """스캔 한 장의 법선에서 로봇 전방(x) 정보 비율 Σnx²/N, 그리고 약한 방향 비율 λmin/λmax. 점이 부족하면 None."""
    r = np.asarray(ranges, dtype=float)
    ok = np.isfinite(r) & (r > range_min) & (r < range_max)
    a = angle_min + angle_increment * np.arange(r.size)
    pts = np.stack([r * np.cos(a), r * np.sin(a)], 1)
    normals = []
    for i in range(half, r.size - half):
        idx = np.arange(i - half, i + half + 1)
        if not ok[idx].all():
            continue
        p = pts[idx]
        if np.max(np.linalg.norm(np.diff(p, axis=0), axis=1)) > max_step:   # 불연속(다른 물체)을 가로지르는 창은 버린다
            continue
        w, v = np.linalg.eigh(np.cov((p - p.mean(0)).T))
        if w[1] <= 0 or w[0] / w[1] > 0.2:                                   # 직선으로 보기 어려운 창
            continue
        normals.append(v[:, 0])
    if len(normals) < 20:
        return None
    n = np.array(normals)
    m = n.T @ n / len(n)
    w = np.linalg.eigvalsh(m)
    return float(m[0, 0] / np.trace(m)), float(w[0] / w[1]), len(n)


def read_bag(path):
    import rosbag2_py
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan
    types = {'/odometry/lidar_odom': Odometry, '/odom': Odometry, '/scan': LaserScan}
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    data = {k: [] for k in types}
    while r.has_next():
        topic, raw, _ = r.read_next()
        data[topic].append(deserialize_message(raw, types[topic]))
    return data


def analyse(data, assume_stationary):
    stamp = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    lidar = sorted((stamp(m), m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x) for m in data['/odometry/lidar_odom'])
    wheel = sorted((stamp(m), m.twist.twist.linear.x, m.twist.twist.angular.z) for m in data['/odom'])
    out = {'lidar_odom_samples': len(lidar), 'wheel_samples': len(wheel), 'scan_samples': len(data['/scan'])}
    if len(lidar) < 100:
        return dict(out, verdict='INCONCLUSIVE', why='LiDAR odom 표본 100개 미만')
    speeds = lidar_speeds(lidar)
    if wheel:
        wt = np.array([w[0] for w in wheel])

        def still(t):
            k = int(np.searchsorted(wt, t))
            k = min(max(k, 0), len(wheel) - 1)
            return abs(wt[k] - t) <= 0.3 and abs(wheel[k][1]) < 0.005 and abs(wheel[k][2]) < 0.01
        mask = [still(t) for t, _ in speeds]
        out['stationary_source'] = '/odom'
    elif assume_stationary:
        mask = [True] * len(speeds)
        out['stationary_source'] = '사용자 지정(--assume-stationary)'
    else:
        return dict(out, verdict='INCONCLUSIVE', why='/odom 없음: 정지 구간을 알 수 없음')
    segments, cur = [], []
    for s, m in zip(speeds, mask):
        if m:
            cur.append(s)
        elif cur:
            segments.append(cur)
            cur = []
    segments += [cur] if cur else []
    still_speeds = [v for seg in segments for _, v in seg]
    delays = [d for seg in segments for d in detection_delays(seg)]
    if len(still_speeds) < 100 or len(delays) < 50:
        return dict(out, verdict='INCONCLUSIVE', why='정지 표본 부족(표본 %d, 시작점 %d)' % (len(still_speeds), len(delays)))
    hit = np.array([d for d in delays if d is not None])
    out['stationary_samples'] = len(still_speeds)
    out['share_at_or_above_threshold'] = round(float(np.mean(np.array(still_speeds) >= STALL_SPEED)), 4)
    out['stall_start_points'] = len(delays)
    out['share_not_confirmed_within_5s'] = round(1.0 - len(hit) / len(delays), 4)
    out['confirm_delay_s'] = {'median': round(float(np.median(hit)), 2), 'p95': round(float(np.percentile(hit, 95)), 2)} if hit.size else None
    info = [forward_information(m.ranges, m.angle_min, m.angle_increment, m.range_min, m.range_max) for m in data['/scan'][::10]]
    info = [i for i in info if i]
    out['scan_geometry'] = {'scans': len(info), 'forward_information_median': round(float(np.median([i[0] for i in info])), 4),
                            'weak_axis_ratio_median': round(float(np.median([i[1] for i in info])), 4)} if info else None
    return dict(out, verdict='MEASURED')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bags', nargs='+')
    ap.add_argument('--assume-stationary', action='store_true')
    a = ap.parse_args()
    bad = 0
    for path in a.bags:
        try:
            result = analyse(read_bag(path), a.assume_stationary)
        except RuntimeError as exc:
            result = {'verdict': 'INCONCLUSIVE', 'why': 'OPEN_FAILED ' + str(exc)[:80]}
        bad += result['verdict'] != 'MEASURED'
        print(json.dumps(dict(bag=path, **result), ensure_ascii=False))
    return 3 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
