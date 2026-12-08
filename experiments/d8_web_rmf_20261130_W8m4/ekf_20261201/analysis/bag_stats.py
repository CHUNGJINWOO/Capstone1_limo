#!/usr/bin/env python3
"""[Claude-04] 개발용 실차 bag(읽기 전용)에서 EKF 공분산 근거를 센다: 정지 잡음·편향, 바퀴 vx와 ICP vx 차, 자이로 z와 ICP wz 차.
참값이 없다: '차'는 두 센서의 불일치이며 어느 쪽 오차인지 가르지 않는다. 사용: python3 bag_stats.py <bag 폴더> [...]"""
import json, sys
from pathlib import Path
import numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def read(uri, topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(uri), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in types]))
    out = {t: [] for t in topics}
    while r.has_next():
        n, d, _ = r.read_next()
        m = deserialize_message(d, get_message(types[n]))
        s = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if n == '/imu':
            out[n].append((s, m.angular_velocity.z))
        else:
            out[n].append((s, m.twist.twist.linear.x, m.twist.twist.angular.z, m.twist.twist.linear.y))
    return {k: np.array(v) for k, v in out.items()}


def window_mean(a, col, t, half=0.15):
    i, j = np.searchsorted(a[:, 0], [t - half, t + half])
    return a[i:j, col].mean() if j > i else np.nan


allr = []
for uri in sys.argv[1:]:
    d = read(uri, ['/odom', '/imu', '/odometry/lidar_odom'])
    o, g, l = d['/odom'], d['/imu'], d['/odometry/lidar_odom']
    if not len(o) or not len(g) or not len(l):
        print(uri, 'MISSING'); continue
    lt = l[:, 0]
    wv = np.array([window_mean(o, 1, t - 0.05) for t in lt]); ww = np.array([window_mean(o, 2, t - 0.05) for t in lt])
    gz = np.array([window_mean(g, 1, t - 0.05) for t in lt])
    ok = np.isfinite(wv) & np.isfinite(gz)
    still = ok & (np.abs(wv) < 1e-3) & (np.abs(ww) < 1e-3) & (np.abs(l[:, 1]) < 0.02) & (np.abs(l[:, 2]) < 0.03)
    straight = ok & (np.abs(wv) > 0.04) & (np.abs(ww) < 0.05)
    turn = ok & (np.abs(gz) > 0.15)
    sm = (g[:, 0] > 0)
    gs = np.array([window_mean(o, 1, t) for t in g[::20, 0]]), g[::20, 1]
    q = lambda v: None if not len(v) else [round(float(np.median(v)), 4), round(float(1.4826 * np.median(np.abs(v - np.median(v)))), 4), round(float(np.std(v)), 4)]
    wwo = np.array([window_mean(o, 2, t) for t in g[:, 0][::10]]); gsub = g[::10, 1]
    gstill = gsub[(np.abs(wwo) < 1e-3) & (np.abs(np.array([window_mean(o, 1, t) for t in g[:, 0][::10]])) < 1e-3)]
    r = {'bag': Path(uri).parent.name, 'n_icp': len(l), 'still_n': int(still.sum()), 'straight_n': int(straight.sum()), 'turn_n': int(turn.sum()),
         'still_gyro_med_mad_std': q(gstill), 'still_icp_vx': q(l[still, 1]), 'still_icp_wz': q(l[still, 2]),
         'straight_icp_minus_wheel_vx': q(l[straight, 1] - wv[straight]), 'straight_icp_over_wheel_p50': round(float(np.median(l[straight, 1] / wv[straight])), 3) if straight.sum() else None,
         'turn_icp_minus_gyro_wz': q(l[turn, 2] - gz[turn]), 'turn_icp_over_gyro_p50': round(float(np.median(l[turn, 2] / gz[turn])), 3) if turn.sum() else None,
         'turn_wheel_over_gyro_p50': round(float(np.median(ww[turn] / gz[turn])), 3) if turn.sum() else None,
         'max_abs_wheel_vy': round(float(np.abs(o[:, 3]).max()), 4), 'max_dt_imu': round(float(np.diff(g[:, 0]).max()), 3), 'max_dt_odom': round(float(np.diff(o[:, 0]).max()), 3)}
    allr.append(r)
    print(json.dumps(r))
json.dump(allr, open('bag_stats.json', 'w'), indent=1)
