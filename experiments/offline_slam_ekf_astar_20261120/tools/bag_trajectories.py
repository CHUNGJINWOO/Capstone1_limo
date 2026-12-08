#!/usr/bin/env python3
"""Extract odometry / TF trajectories from a rosbag2 (sqlite3, read-only) and summarize drift as SLAM sees it. Needs the ROS 2 Humble environment.

usage: bag_trajectories.py BAG_DIR --out OUT_PREFIX
Writes OUT_PREFIX.npz (time series) and OUT_PREFIX.json (summary). Nothing here is ground truth: 'drift' means disagreement between estimators
or the size of the map->odom correction SLAM had to apply, not an absolute position error.
"""
import argparse, json, math, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('bag'); ap.add_argument('--out', required=True)
    a = ap.parse_args()
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = {'/odom', '/odom_nav2', '/odometry/lidar_odom', '/tf', '/imu'}
    msgs = {t: get_message(types[t]) for t in want if t in types}
    odom = {k: [] for k in ('/odom', '/odom_nav2', '/odometry/lidar_odom')}
    imu = []
    tfs = {'map_odom': [], 'odom_base': []}
    while r.has_next():
        topic, data, t_ns = r.read_next()
        if topic not in msgs:
            continue
        m = deserialize_message(data, msgs[topic])
        if topic in odom:
            p = m.pose.pose
            odom[topic].append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.position.x, p.position.y, yaw_of(p.orientation), m.twist.twist.linear.x, m.twist.twist.angular.z))
        elif topic == '/imu':
            imu.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.angular_velocity.z, m.linear_acceleration.x, m.linear_acceleration.y, yaw_of(m.orientation)))
        elif topic == '/tf':
            for tr in m.transforms:
                key = ('map_odom' if (tr.header.frame_id, tr.child_frame_id) == ('map', 'odom') else
                       'odom_base' if (tr.header.frame_id, tr.child_frame_id) == ('odom', 'base_footprint') else None)
                if key:
                    tt = tr.transform
                    tfs[key].append((tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9, tt.translation.x, tt.translation.y, yaw_of(tt.rotation)))
    arr = {k: np.array(v) for k, v in {**odom, **tfs}.items() if v}
    if imu:
        arr['imu'] = np.array(imu)
    np.savez(a.out + '.npz', **{k.strip('/').replace('/', '_'): v for k, v in arr.items()})
    S = {'bag': a.bag, 'counts': {k: int(len(v)) for k, v in arr.items()}}

    def path_len(x):
        return float(np.sum(np.hypot(np.diff(x[:, 1]), np.diff(x[:, 2])))) if len(x) > 1 else None

    def yaw_unwrapped_total(x):
        d = np.array([wrap(b - c) for b, c in zip(x[1:, 3], x[:-1, 3])]) if len(x) > 1 else np.array([])
        return float(d.sum()), float(np.abs(d).sum())
    for k in ('/odom', '/odom_nav2', '/odometry/lidar_odom'):
        if k in arr:
            net, tot = yaw_unwrapped_total(arr[k])
            S[k] = {'duration_s': round(float(arr[k][-1, 0] - arr[k][0, 0]), 1), 'path_length_m': round(path_len(arr[k]), 3), 'net_yaw_deg': round(math.degrees(net), 2), 'sum_abs_yaw_deg': round(math.degrees(tot), 1),
                    'end_minus_start_m': round(float(np.hypot(arr[k][-1, 1] - arr[k][0, 1], arr[k][-1, 2] - arr[k][0, 2])), 3)}
    # SLAM-corrected pose: T_map_base = T_map_odom(t) * T_odom_base(t)
    if 'map_odom' in arr and 'odom_base' in arr:
        mo, ob = arr['map_odom'], arr['odom_base']
        idx = np.clip(np.searchsorted(mo[:, 0], ob[:, 0]) - 1, 0, len(mo) - 1)
        c, s = np.cos(mo[idx, 3]), np.sin(mo[idx, 3])
        x = mo[idx, 1] + c * ob[:, 1] - s * ob[:, 2]
        y = mo[idx, 2] + s * ob[:, 1] + c * ob[:, 2]
        yaw = np.array([wrap(a_ + b_) for a_, b_ in zip(mo[idx, 3], ob[:, 3])])
        mb = np.column_stack((ob[:, 0], x, y, yaw))
        np.save(a.out + '_map_base.npy', mb)
        S['slam_corrected_map_base'] = {'path_length_m': round(path_len(mb), 3), 'end_minus_start_m': round(float(np.hypot(x[-1] - x[0], y[-1] - y[0])), 3), 'bbox_m': [round(float(np.ptp(x)), 2), round(float(np.ptp(y)), 2)]}
        mo_t = mo[:, 0] - mo[0, 0]
        d = np.hypot(mo[:, 1] - mo[0, 1], mo[:, 2] - mo[0, 2])
        dyaw = np.degrees(np.array([wrap(v - mo[0, 3]) for v in mo[:, 3]]))
        S['map_to_odom_correction'] = {'samples': int(len(mo)), 'final_translation_m': round(float(d[-1]), 3), 'max_translation_m': round(float(d.max()), 3),
                                       'final_yaw_deg': round(float(dyaw[-1]), 2), 'max_abs_yaw_deg': round(float(np.abs(dyaw).max()), 2)}
        step = np.hypot(np.diff(mo[:, 1]), np.diff(mo[:, 2])) + 0.5 * np.abs(np.diff(mo[:, 3]))
        jumps = np.where(step > 0.05)[0]
        S['map_to_odom_jumps_over_5cm'] = {'count': int(len(jumps)), 'at_s': [round(float(mo_t[j]), 1) for j in jumps[:40]], 'size_m': [round(float(step[j]), 3) for j in jumps[:40]]}
        # revisit detection in the SLAM frame: positions within 0.35 m, at least 60 s apart
        t = mb[:, 0] - mb[0, 0]
        sub = np.arange(0, len(mb), max(1, len(mb) // 1500))
        P, T = mb[sub, 1:3], t[sub]
        D = np.hypot(P[:, None, 0] - P[None, :, 0], P[:, None, 1] - P[None, :, 1])
        gap = np.abs(T[:, None] - T[None, :])
        rv = np.argwhere((D < 0.35) & (gap > 60.0))
        S['revisits_in_slam_frame'] = {'pairs_within_0p35m_and_60s_apart': int(len(rv) // 2), 'first_pairs_s': [[round(float(T[i]), 0), round(float(T[j]), 0)] for i, j in rv[:6]]}
    # odom estimator disagreement (same clock): yaw drift ICP vs wheel
    if '/odom' in arr and '/odom_nav2' in arr:
        w, f = arr['/odom'], arr['/odom_nav2']
        i = np.clip(np.searchsorted(w[:, 0], f[:, 0]), 0, len(w) - 1)
        dyw = np.degrees(np.unwrap(w[i, 3]) - np.unwrap(f[:, 3]))
        dyw -= dyw[0]
        S['wheel_minus_icp_yaw_deg'] = {'final': round(float(dyw[-1]), 2), 'max_abs': round(float(np.abs(dyw).max()), 2)}
        dxy = np.hypot((w[i, 1] - w[0, 1]) - (f[:, 1] - f[0, 1]), (w[i, 2] - w[0, 2]) - (f[:, 2] - f[0, 2]))
        S['wheel_vs_icp_position_gap_m'] = {'final': round(float(dxy[-1]), 3), 'max': round(float(dxy.max()), 3)}
    json.dump(S, open(a.out + '.json', 'w'), indent=1)
    print(json.dumps(S, indent=1))


if __name__ == '__main__':
    main()
