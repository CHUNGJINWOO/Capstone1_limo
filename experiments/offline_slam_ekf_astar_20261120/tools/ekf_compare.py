#!/usr/bin/env python3
"""Compare wheel odom, F4 (ICP), F1b (EKF) and F5_improved (EKF) trajectories from one bag replay. GT-free.
usage: ekf_compare.py TRAJ_PREFIX EKF_RUN_DIR --name NAME [--win 5] [--json OUT]
  TRAJ_PREFIX: output prefix of bag_trajectories.py (needs .npz and _map_base.npy); EKF_RUN_DIR: run_ekf_replay.sh output (odom.csv).
Reference = SLAM-corrected pose recorded in the same run (map->odom * odom->base_footprint). It is NOT ground truth, and it is built on F4 odometry, so F4 is
favoured. Windows that contain a map->odom jump are excluded. RPE = relative pose error over --win seconds, expressed in each estimator's own odom frame."""
import argparse, csv, json, math, numpy as np
ap = argparse.ArgumentParser(); ap.add_argument('traj'); ap.add_argument('run'); ap.add_argument('--name', default=''); ap.add_argument('--win', type=float, default=5.0); ap.add_argument('--json')
a = ap.parse_args()
Z = np.load(a.traj + '.npz')
wrap = lambda x: (x + np.pi) % (2 * np.pi) - np.pi
tr = {}
for row in csv.DictReader(open(a.run + '/odom.csv')):
    tr.setdefault(row['topic'], []).append([float(row[k]) for k in ('t', 'x', 'y', 'yaw', 'vx', 'wz', 'cxx', 'cyy', 'cyaw')])
tr = {k: np.array(v) for k, v in tr.items()}
# clip every estimator to the time span where ALL recorded inputs exist: after the bag ends an EKF keeps extrapolating its last velocity (a replay artifact)
t_end = min([tr[k][-1, 0] for k in ('/odom', '/odometry/lidar_odom') if k in tr] + ([float(Z['imu'][-1, 0])] if 'imu' in Z.files else []))
tr = {k: v[v[:, 0] <= t_end] for k, v in tr.items()}
names = {'/odom': 'wheel', '/odometry/lidar_odom': 'F4_icp', '/odometry/ekf_tuned': 'F1b_ekf', '/odometry/f5_improved': 'F5_ekf'}
mb = np.load(a.traj + '_map_base.npy') if True else None
mo = Z['map_odom'] if 'map_odom' in Z.files else None


def interp_pose(P, t):
    x = np.interp(t, P[:, 0], P[:, 1]); y = np.interp(t, P[:, 0], P[:, 2]); th = np.interp(t, P[:, 0], np.unwrap(P[:, 3]))
    return x, y, th


def rel(p0, p1):
    c, s = math.cos(p0[2]), math.sin(p0[2]); dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    return (c * dx + s * dy, -s * dx + c * dy, wrap(p1[2] - p0[2]))


jump_t = []
if mo is not None and len(mo) > 2:
    st = np.hypot(np.diff(mo[:, 1]), np.diff(mo[:, 2])) + 0.5 * np.abs(wrap(np.diff(mo[:, 3])))
    jump_t = mo[1:][st > 0.03, 0]
res = {'name': a.name, 'window_s': a.win, 'estimators': {}}
imu = Z['imu'] if 'imu' in Z.files else None
for k, label in names.items():
    if k not in tr:
        continue
    P = tr[k]
    d = {'samples': int(len(P)), 'rate_hz': round(len(P) / max(1e-6, P[-1, 0] - P[0, 0]), 1)}
    d['path_length_m'] = round(float(np.sum(np.hypot(np.diff(P[:, 1]), np.diff(P[:, 2])))), 3)
    d['net_yaw_deg'] = round(float(np.degrees(np.sum(wrap(np.diff(P[:, 3]))))), 1)
    d['clipped_to_s'] = round(float(P[-1, 0] - P[0, 0]), 1)
    t0, t1 = max(P[0, 0], mb[0, 0]), min(P[-1, 0], mb[-1, 0])
    errs, yerrs, gerrs = [], [], []
    for ts in np.arange(t0, t1 - a.win, a.win / 2):
        if any((jump_t > ts) & (jump_t < ts + a.win)):
            continue
        e0, e1 = interp_pose(P, ts), interp_pose(P, ts + a.win); r0, r1 = interp_pose(mb, ts), interp_pose(mb, ts + a.win)
        re, rr = rel(e0, e1), rel(r0, r1)
        errs.append(math.hypot(re[0] - rr[0], re[1] - rr[1])); yerrs.append(abs(wrap(re[2] - rr[2])))
        if imu is not None:
            m = (imu[:, 0] >= ts) & (imu[:, 0] < ts + a.win)
            if m.sum() > 5:
                gerrs.append(abs(wrap(re[2] - np.trapz(imu[m, 1], imu[m, 0]))))
    if errs:
        d['rpe_trans_m_median'] = round(float(np.median(errs)), 3); d['rpe_trans_m_p90'] = round(float(np.percentile(errs, 90)), 3)
        d['rpe_yaw_deg_median'] = round(float(np.degrees(np.median(yerrs))), 2); d['rpe_yaw_deg_p90'] = round(float(np.degrees(np.percentile(yerrs, 90))), 2)
        d['windows'] = len(errs)
    if gerrs:
        d['yaw_vs_gyro_integral_deg_median'] = round(float(np.degrees(np.median(gerrs))), 2); d['yaw_vs_gyro_integral_deg_p90'] = round(float(np.degrees(np.percentile(gerrs, 90))), 2)
    dp = np.hypot(np.diff(P[:, 1]), np.diff(P[:, 2])); dyy = np.abs(wrap(np.diff(P[:, 3])))
    d['pos_steps_over_0p3m'] = int((dp > 0.3).sum()); d['max_pos_step_m'] = round(float(dp.max()), 2)
    d['yaw_steps_over_20deg'] = int((dyy > np.radians(20)).sum()); d['max_yaw_step_deg'] = round(float(np.degrees(dyy.max())), 1)
    res['estimators'][label] = d
if imu is not None:
    res['imu_wz_mean_rad_s'] = round(float(imu[:, 1].mean()), 5); res['imu_wz_std_rad_s'] = round(float(imu[:, 1].std()), 5)
print(json.dumps(res, indent=1))
if a.json:
    json.dump(res, open(a.json, 'w'), indent=1)
