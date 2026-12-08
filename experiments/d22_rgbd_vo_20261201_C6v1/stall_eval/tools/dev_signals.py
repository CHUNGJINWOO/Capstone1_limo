#!/usr/bin/env python3
"""[12-01] STALL 판정에 쓸 신호 분석 — 개발 기록(Claude-03이 이미 본 기록)만 읽는다. 분리 평가 자료는 열지 않는다.

사용(저장소 루트, ROS source 뒤): python3 -s -B <이 파일> <새 결과 폴더>
rosbag 읽기 전용, ROS 통신 없음. 시간은 메시지 header stamp(cmd_vel 은 stamp 가 없어 bag 수신 시각을 그대로 사용).
r1 은 bag 수신 시각을 써서 몰려 도착한 구간의 LiDAR 속도가 부풀었다(보존). r2 부터 stamp + 창 길이 1.2 s 이상.
"""
import json
import math
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

LD = 'local_data/'
R = LD + 'robot_originals_20261122/limo-real-auto-mapping__'
L = LD + 'raw_results/limo_runs/'
DEV = [R + '20261113_run_%03d/bag' % n for n in (1, 4, 5, 6, 7, 8, 9, 10, 11, 12, 16, 19, 20)] + [
    R + '20261118_run_003/bag', R + '20261118_run_004_bag_recovered_copy/bag',
    LD + 'raw_results/real_limo_depth_map_deploy_20261118_01/20261118_run_001_verified/bag'] + [
    L + '20261119_%s/rosbag' % n for n in ('auto_map_01', 'auto_map_02', 'auto_map_full_02', 'auto_map_full_03',
                                           'auto_map_resumed', 'locked_verify', 'auto_map_depth')]
TOPICS = ('/odom', '/imu', '/odometry/lidar_odom', '/scan', '/cmd_vel', '/cmd_vel_locked', '/cmd_vel_raw')


def read(path):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = [t for t in TOPICS if t in types]
    r.set_filter(rosbag2_py.StorageFilter(topics=want))
    cls = {t: get_message(types[t]) for t in want}
    d = {t: [] for t in TOPICS}
    scan_i = 0
    off = []
    while r.has_next():
        name, raw, ts = r.read_next()
        if name == '/scan':
            scan_i += 1
            if scan_i % 5:
                continue
        m = deserialize_message(raw, cls[name])
        t = ts * 1e-9
        if hasattr(m, 'header'):
            h = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            off.append(t - h)
            t = h
        if name == '/odom':
            d[name].append((t, m.twist.twist.linear.x, m.twist.twist.angular.z))
        elif name == '/imu':
            d[name].append((t, m.angular_velocity.z, m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z))
        elif name == '/odometry/lidar_odom':
            p, q = m.pose.pose.position, m.pose.pose.orientation
            d[name].append((t, p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                            m.pose.covariance[0]))
        elif name == '/scan':
            d[name].append((t, observability(m)))
        else:
            d[name].append((t, m.linear.x, m.angular.z))
    shift = float(np.median(off)) if off else 0.0
    for k in ('/cmd_vel', '/cmd_vel_locked', '/cmd_vel_raw'):
        d[k] = [(x[0] - shift,) + x[1:] for x in d[k]]
    out = {k: (np.array(sorted(v)) if v else np.empty((0, 5))) for k, v in d.items()}
    out['offset'] = dict(p50=shift, p01=float(np.percentile(off, 1)), p99=float(np.percentile(off, 99))) if off else None
    return out


def observability(m):
    """스캔의 병진 관측성: 이웃 점으로 구한 법선의 2×2 정보행렬 λmin/λmax (평행 벽이면 0, 방 모서리면 클수록 좋음)."""
    r = np.asarray(m.ranges, float)
    a = m.angle_min + np.arange(len(r)) * m.angle_increment
    ok = np.isfinite(r) & (r > max(m.range_min, 0.05)) & (r < min(m.range_max, 8.0))
    p = np.stack((r * np.cos(a), r * np.sin(a)), 1)
    k = 3
    n = []
    for i in range(k, len(r) - k, 2):
        s = slice(i - k, i + k + 1)
        if not ok[s].all():
            continue
        q = p[s] - p[s].mean(0)
        if np.linalg.norm(p[i + k] - p[i - k]) > 0.5:
            continue
        w, v = np.linalg.eigh(q.T @ q)
        if w[0] > 0.15 * w[1]:
            continue
        n.append(v[:, 0])
    if len(n) < 20:
        return float('nan')
    n = np.array(n)
    w = np.linalg.eigvalsh(n.T @ n)
    return float(w[0] / w[1])


def seg(a, t0, t1):
    return a[np.searchsorted(a[:, 0], t0):np.searchsorted(a[:, 0], t1)]


def integ(a, col):
    if len(a) < 2:
        return float('nan')
    return float(np.sum(0.5 * (a[1:, col] + a[:-1, col]) * np.diff(a[:, 0])))


def one(path):
    try:
        d = read(path)
    except RuntimeError as exc:
        return {'path': path, 'error': str(exc)[:80]}
    odom, imu, lid, scan = d['/odom'], d['/imu'], d['/odometry/lidar_odom'], d['/scan']
    cmd = next((d[t] for t in ('/cmd_vel_raw', '/cmd_vel_locked', '/cmd_vel') if len(d[t])), np.empty((0, 3)))
    out = {'path': path, 'n': {k: int(len(v)) for k, v in d.items() if k != 'offset'}, 'offset': d['offset'], 'rot': [], 'fwd': [], 'still': [],
           'imu_gap': {}, 'lag': [], 'cov': sorted({round(float(c), 6) for c in lid[:, 4]}) if len(lid) else []}
    if len(imu) > 10:
        gap = np.diff(imu[:, 0])
        same = np.diff(imu[:, 1]) == 0
        out['imu_gap'] = dict(max=float(gap.max()), over02=int((gap > 0.2).sum()), over05=int((gap > 0.5).sum()),
                              dur=float(imu[-1, 0] - imu[0, 0]), same_frac=float(same.mean()))
    if len(odom) < 50:
        return out
    t = odom[0, 0]
    last_still = None
    while t + 1.5 < odom[-1, 0]:
        W = seg(odom, t, t + 1.5)
        t0, t1 = t, t + 1.5
        t += 0.25
        if len(W) < 20 or np.max(np.diff(W[:, 0])) > 0.3 or W[-1, 0] - W[0, 0] < 1.3:
            continue
        v, wz = W[:, 1], W[:, 2]
        row = {'t': float(t0), 'v': float(np.median(np.abs(v))), 'w': float(np.median(np.abs(wz)))}
        I = seg(imu, t0, t1)
        if len(I) >= 50 and np.max(np.diff(I[:, 0])) <= 0.2 and I[-1, 0] - I[0, 0] >= 1.3:
            row['gyro_ang'] = integ(I, 1)
            row['wheel_ang'] = integ(W, 2)
            row['gyro_abs_med'] = float(np.median(np.abs(I[:, 1])))
            row['acc_std'] = float(np.std(np.linalg.norm(I[:, 2:5], axis=1)))
        P = seg(lid, t0, t1)
        if len(P) >= 10 and np.max(np.diff(P[:, 0])) <= 0.35 and P[-1, 0] - P[0, 0] >= 1.2:
            row['lid_net'] = float(math.hypot(P[-1, 1] - P[0, 1], P[-1, 2] - P[0, 2]) * 1.5 / (P[-1, 0] - P[0, 0]))
            row['lid_ang'] = float(np.diff(np.unwrap(P[:, 3])).sum() * 1.5 / (P[-1, 0] - P[0, 0]))
            # 노드와 같은 3표본 속도
            s3 = np.hypot(P[2:, 1] - P[:-2, 1], P[2:, 2] - P[:-2, 2]) / np.maximum(P[2:, 0] - P[:-2, 0], 1e-3)
            row['lid_s3_below'] = float(np.mean(s3 < 0.025))
        S = seg(scan, t0, t1) if len(scan) else scan
        if len(S) and np.isfinite(S[:, 1]).any():
            row['obs'] = float(np.nanmedian(S[:, 1]))
        C = seg(cmd, t0, t1) if len(cmd) else cmd
        if len(C):
            row['cmd_v'] = float(np.median(np.abs(C[:, 1])))
            row['cmd_w'] = float(np.median(np.abs(C[:, 2])))
        still = np.all(np.abs(v) < 0.005) and np.all(np.abs(wz) < 0.01)
        if still:
            out['still'].append(row)
            last_still = t1
        else:
            row['since_still'] = None if last_still is None else float(t0 - last_still)
            if np.mean(np.abs(wz) >= 0.2) >= 0.9 and row['v'] < 0.02:
                row['kind'] = 'inplace'
                out['rot'].append(row)
            elif np.mean(np.abs(wz) >= 0.2) >= 0.9:
                row['kind'] = 'arc'
                out['rot'].append(row)
            if np.all(np.abs(v) >= 0.06):
                out['fwd'].append(row)
    # 바퀴 wz 와 자이로의 시간차(회전이 있는 10 s 창, ±0.3 s, 10 ms 격자)
    if len(imu) > 100:
        t = odom[0, 0]
        while t + 10 < odom[-1, 0]:
            g = np.arange(t, t + 10, 0.01)
            t += 10
            a = np.interp(g, odom[:, 0], odom[:, 2])
            b = np.interp(g, imu[:, 0], imu[:, 1])
            if np.std(a) < 0.1:
                continue
            lags = np.arange(-30, 31)
            c = [np.corrcoef(a[30:-30], np.roll(b, -k)[30:-30])[0, 1] for k in lags]
            k = int(np.argmax(c))
            res = np.roll(b, -lags[k])[30:-30] - a[30:-30]
            out['lag'].append((float(lags[k] * 0.01), float(c[k]), float(c[30]), float(np.std(res)), float(np.std(a[30:-30]))))
    return out


def pct(x, q=(1, 5, 50, 95, 99)):
    x = np.asarray([v for v in x if v is not None and np.isfinite(v)], float)
    return None if not len(x) else dict(n=int(len(x)), **{'p%02d' % k: round(float(np.percentile(x, k)), 4) for k in q})


def longest(rows, cond):
    """0.25 s 간격 창에서 조건이 연속으로 성립한 최장 길이(창 수)와 6창(≈1.5 s) 이상 구간 수."""
    best = run = events = 0
    prev = None
    for r in rows:
        if cond(r) and prev is not None and abs(r['t'] - prev - 0.25) < 0.01:
            run += 1
        elif cond(r):
            run = 1
        else:
            run = 0
        prev = r['t']
        best = max(best, run)
        events += int(run == 6)
    return best, events


def summarize(res):
    ok = [r for r in res if 'error' not in r]
    s = {'bags_ok': len(ok), 'errors': [r for r in res if 'error' in r]}
    rot = [x for r in ok for x in r['rot'] if 'gyro_ang' in x]
    for kind in ('inplace', 'arc'):
        k = [x for x in rot if x['kind'] == kind and abs(x['wheel_ang']) >= 0.15]
        ratio = [x['gyro_ang'] / x['wheel_ang'] for x in k]
        lr = [x['lid_ang'] / x['gyro_ang'] for x in k if 'lid_ang' in x and abs(x['gyro_ang']) >= 0.15]
        s['rot_' + kind] = {
            'windows': len(k), 'bags': len({r['path'] for r in ok for x in r['rot'] if x.get('kind') == kind and 'gyro_ang' in x}),
            'gyro_over_wheel': pct(ratio), 'lidar_over_gyro': pct(lr),
            'frac_ratio_below': {str(th): (round(float(np.mean(np.array(ratio) < th)), 4) if ratio else None) for th in (0.1, 0.3, 0.5, 0.7)},
            'first_2s_after_still_ratio': pct([x['gyro_ang'] / x['wheel_ang'] for x in k if x.get('since_still') is not None and x['since_still'] <= 2.0]),
            'cmd_w_present_frac': round(float(np.mean([x.get('cmd_w', 0) > 0.05 for x in k])), 3) if k else None,
            'wheel_w': pct([x['w'] for x in k])}
    for th in (0.3, 0.5, 0.7):
        ev = [(r['path'][-40:],) + longest(r['rot'], lambda x: 'gyro_ang' in x and abs(x['wheel_ang']) >= 0.15
                                            and x['gyro_ang'] / x['wheel_ang'] < th) for r in ok]
        s['rot_rule_runs_%s' % th] = {'longest_windows': max(e[1] for e in ev), 'events_ge_1.5s': sum(e[2] for e in ev),
                                      'bags': [e for e in ev if e[2]]}
    still = [x for r in ok for x in r['still']]
    fwd = [x for r in ok for x in r['fwd']]
    s['still'] = {'windows': len(still), 'gyro_abs_med': pct([x.get('gyro_abs_med') for x in still]),
                  'lid_net_m_per_1.5s': pct([x.get('lid_net') for x in still]), 'lid_ang_abs': pct([abs(x['lid_ang']) for x in still if 'lid_ang' in x]),
                  'acc_std': pct([x.get('acc_std') for x in still])}
    s['forward'] = {'windows': len(fwd), 'lid_net_m_per_1.5s': pct([x.get('lid_net') for x in fwd]),
                    'lid_net_over_wheel': pct([x['lid_net'] / (x['v'] * 1.5) for x in fwd if 'lid_net' in x and x['v'] > 0]),
                    'frac_net_below_0.0375': round(float(np.mean([x['lid_net'] < 0.0375 for x in fwd if 'lid_net' in x])), 5),
                    'acc_std': pct([x.get('acc_std') for x in fwd])}
    for name, lo, hi in (('obs_lt_0.05', 0, 0.05), ('obs_0.05_0.15', 0.05, 0.15), ('obs_ge_0.15', 0.15, 9)):
        a = [x for x in fwd if 'obs' in x and lo <= x['obs'] < hi and 'lid_net' in x]
        b = [x for x in still if 'obs' in x and lo <= x['obs'] < hi and 'lid_net' in x]
        s[name] = {'fwd_windows': len(a), 'fwd_lid_over_wheel': pct([x['lid_net'] / (x['v'] * 1.5) for x in a]),
                   'fwd_frac_net_below_0.0375': round(float(np.mean([x['lid_net'] < 0.0375 for x in a])), 5) if a else None,
                   'still_windows': len(b), 'still_lid_net': pct([x['lid_net'] for x in b]),
                   'still_s3_below_frac': pct([x['lid_s3_below'] for x in b])}
    lag = [l for r in ok for l in r['lag']]
    s['wheel_gyro_lag'] = {'windows_10s': len(lag), 'lag_s(gyro_behind_+)': pct([l[0] for l in lag]), 'corr_best': pct([l[1] for l in lag]),
                           'corr_zero': pct([l[2] for l in lag]), 'resid_std': pct([l[3] for l in lag]), 'wheel_std': pct([l[4] for l in lag])}
    g = [r['imu_gap'] for r in ok if r.get('imu_gap')]
    s['imu_gap'] = {'bags': len(g), 'max_s': max((x['max'] for x in g), default=None), 'gaps_over_0.2s': sum(x['over02'] for x in g),
                    'gaps_over_0.5s': sum(x['over05'] for x in g), 'hours': round(sum(x['dur'] for x in g) / 3600, 2),
                    'identical_consecutive_gyro_frac': pct([x['same_frac'] for x in g])}
    cov = {round(float(c), 6) for r in ok for c in r.get('cov', [])}
    s['lidar_cov_values'] = sorted(cov)
    return s


def main():
    out = Path(sys.argv[1])
    out.mkdir(parents=False, exist_ok=False)
    with Pool(6) as pool:
        res = pool.map(one, DEV, chunksize=1)
    (out / 'rows.json').write_text(json.dumps(res))
    s = summarize(res)
    (out / 'summary.json').write_text(json.dumps(s, indent=1, ensure_ascii=False))
    print(json.dumps(s, indent=1, ensure_ascii=False))
    print('수신−stamp 지연', [(r['path'][-30:], r.get('offset') and round(r['offset']['p99'] - r['offset']['p01'], 3)) for r in res])
    for r in res:
        print(r['path'][-55:], r.get('error') or (r['n'], 'rot', len(r['rot']), 'fwd', len(r['fwd']), 'still', len(r['still'])))


if __name__ == '__main__':
    main()
