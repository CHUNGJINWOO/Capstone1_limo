#!/usr/bin/env python3
"""[노트북, 읽기 전용] 주행 rosbag 을 한 시간축(10 Hz)으로 묶는다. ROS 그래프에 참여하지 않으며 새 계측 구독자를 만들지 않는다.

사용(ROS setup 을 source 한 셸): timeline.py <bag 폴더> <새 결과 폴더> [--monitor monitor.jsonl]
결과: timeline.csv, timeline.png, summary.json

학습 메모
  * 명령 경로: /cmd_vel_nav → /cmd_vel_smoothed → /cmd_vel_cm → /cmd_vel_checked → 안전 출력(/safety/status 의 vx·wz).
    최종 /cmd_vel 은 구독자 제한 때문에 기록하지 않는다. 실제 바퀴 속도는 드라이버 /odom 의 twist.
  * 시간축은 bag 수신 시각이다(헤더 시각이 아니다). 그래서 값이 얼마나 오래됐는지는 '마지막 수신 뒤 경과'로 낸다.
  * 없는 토픽은 빈 칸으로 두고 summary 의 missing 에 적는다. 값이 없는 것을 0 으로 채우지 않는다.
  * '회전 명령 무응답' = 1 s 동안 |wz 안전 출력| 평균 > 0.05 이고 직진 거의 0 인데 바퀴 회전 평균 < 0.03.
"""
import argparse
import bisect
import csv
import json
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import rosbag2_py  # noqa: E402
from rclpy.serialization import deserialize_message  # noqa: E402
from rosidl_runtime_py.utilities import get_message  # noqa: E402

CMDS = {'/cmd_vel_nav': 'nav', '/cmd_vel_smoothed': 'smoothed', '/cmd_vel_cm': 'cm', '/cmd_vel_checked': 'checked'}
FRESH = ['/scan', '/odom', '/imu', '/odometry/filtered', '/safety/status', '/limo_status', '/map']


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag'); ap.add_argument('out'); ap.add_argument('--monitor')
    a = ap.parse_args()
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = set(CMDS) | set(FRESH) | {'/tf', '/amcl_pose', '/safety/backoff_report'}
    series, stamps, events, unreadable = {}, {}, [], {}

    def put(name, t, *values):
        series.setdefault(name, []).append((t, values))

    while reader.has_next():
        topic, data, t = reader.read_next()
        if topic not in wanted:
            continue
        t *= 1e-9
        stamps.setdefault(topic, []).append(t)
        if topic in ('/scan', '/map'):
            continue
        try:
            m = deserialize_message(data, get_message(types[topic]))
        except Exception as exc:                                       # 모르는 메시지 형식: 개수만 알린다
            unreadable[topic] = type(exc).__name__
            continue
        if topic in CMDS:
            put(CMDS[topic], t, m.linear.x, m.angular.z)
        elif topic == '/odom':
            put('wheel', t, m.twist.twist.linear.x, m.twist.twist.angular.z)
        elif topic == '/imu':
            put('imu', t, m.angular_velocity.z)
        elif topic == '/odometry/filtered':
            p = m.pose.pose
            put('ekf', t, p.position.x, p.position.y, yaw_of(p.orientation), m.twist.twist.linear.x, m.twist.twist.angular.z)
        elif topic == '/tf':
            for tr in m.transforms:
                if tr.header.frame_id.lstrip('/') == 'map' and tr.child_frame_id.lstrip('/') == 'odom':
                    v = tr.transform
                    put('map_odom', t, v.translation.x, v.translation.y, yaw_of(v.rotation))
        elif topic == '/amcl_pose':
            p, c = m.pose.pose, m.pose.covariance
            put('amcl', t, p.position.x, p.position.y, yaw_of(p.orientation), c[0], c[7], c[35])
        elif topic == '/safety/status':
            d = json.loads(m.data)
            put('safety', t, d.get('vx'), d.get('wz'), d.get('state'), ';'.join(d.get('reasons') or []))
        elif topic == '/limo_status':
            put('limo', t, getattr(m, 'control_mode', None), getattr(m, 'error_code', None), getattr(m, 'battery_voltage', None))
        elif topic == '/safety/backoff_report':
            events.append({'t': t, 'backoff': json.loads(m.data)})
    if not stamps:
        raise SystemExit('FAIL 읽을 토픽이 하나도 없음')
    t0 = min(v[0] for v in stamps.values()); t1 = max(v[-1] for v in stamps.values())
    grid = np.arange(t0, t1, 0.1)
    cols = {'nav': ['vx', 'wz'], 'smoothed': ['vx', 'wz'], 'cm': ['vx', 'wz'], 'checked': ['vx', 'wz'], 'safety': ['vx', 'wz', 'state', 'reasons'],
            'wheel': ['vx', 'wz'], 'imu': ['wz'], 'ekf': ['x', 'y', 'yaw', 'vx', 'wz'], 'map_odom': ['x', 'y', 'yaw'],
            'amcl': ['x', 'y', 'yaw', 'cxx', 'cyy', 'caa'], 'limo': ['control_mode', 'error_code', 'battery']}
    hold = {'map_odom': 2.0, 'amcl': 1e9, 'limo': 2.0}
    times = {k: [x[0] for x in v] for k, v in series.items()}

    def value(name, t):
        i = bisect.bisect_right(times.get(name, []), t) - 1
        if i < 0 or t - times[name][i] > hold.get(name, 0.5):
            return [None] * len(cols[name])
        return list(series[name][i][1])

    rows = []
    for t in grid:
        row = [round(t - t0, 2)]
        for name in cols:
            row += value(name, t)
        for topic in FRESH:
            ts = stamps.get(topic, [])
            i = bisect.bisect_right(ts, t) - 1
            row.append(None if i < 0 else round(t - ts[i], 3))
        rows.append(row)
    head = ['t'] + ['%s_%s' % (n, c) for n, cs in cols.items() for c in cs] + ['age_' + t.strip('/').replace('/', '_') for t in FRESH]
    out = Path(a.out); out.mkdir(parents=True)
    with open(out / 'timeline.csv', 'w', newline='') as f:
        w = csv.writer(f); w.writerow(head); w.writerows(rows)

    col = lambda n: np.array([np.nan if r[head.index(n)] is None else float(r[head.index(n)]) for r in rows])
    dead = []
    sv, sw, ww = col('safety_vx'), col('safety_wz'), col('wheel_wz')
    for i in range(0, len(rows) - 9, 10):
        if np.nanmean(np.abs(sw[i:i + 10])) > 0.05 and np.nanmean(np.abs(sv[i:i + 10])) < 0.01 and np.nanmean(np.abs(ww[i:i + 10])) < 0.03:
            dead.append(rows[i][0])
    corr = [(x[0] - t0, x[1]) for x in series.get('map_odom', [])]
    jumps, yaw_sum = 0, 0.0
    for (_, p), (_, q) in zip(corr, corr[1:]):
        dyaw = abs(math.atan2(math.sin(q[2] - p[2]), math.cos(q[2] - p[2])))
        yaw_sum += dyaw
        jumps += dyaw > math.radians(3) or math.dist(p[:2], q[:2]) > 0.15
    states = [r[head.index('safety_state')] for r in rows]
    latch = [{'at_s': rows[i][0], 'reasons': rows[i][head.index('safety_reasons')]} for i in range(1, len(rows)) if states[i] == 'LATCHED' and states[i - 1] != 'LATCHED']
    cm = series.get('limo', [])
    summary = {
        'seconds': round(t1 - t0, 1), 'missing': sorted(w for w in wanted if w not in stamps), 'unreadable': unreadable,
        'max_gap_s': {k: round(float(np.max(np.diff(v))), 3) for k, v in stamps.items() if k in FRESH and len(v) > 1},
        'rotation_cmd_without_motion_s': len(dead), 'rotation_cmd_without_motion_at': dead[:30],
        'slam_correction': None if not corr else {'yaw_sum_deg': round(math.degrees(yaw_sum), 1), 'jumps_3deg_or_15cm': int(jumps)},
        'latches': latch, 'control_mode_values': sorted({str(x[1][0]) for x in cm}), 'backoffs': [dict(e, t=round(e['t'] - t0, 1)) for e in events]}
    if a.monitor:
        mon = [json.loads(l) for l in Path(a.monitor).read_text().splitlines()]
        if not mon:
            raise SystemExit('FAIL monitor 기록이 비어 있음')
        summary['monitor'] = {'cpu_max_core_pct_mean': round(float(np.mean([max(m['cpu_pct'].values()) for m in mon])), 1),
                              'temp_c_max': max((v for m in mon for v in m['temp_c'].values()), default=None),
                              'mem_available_mb_min': min(m['mem_mb']['MemAvailable'] for m in mon)}
    (out / 'summary.json').write_text(json.dumps(summary, indent=1, ensure_ascii=False))
    fig, ax = plt.subplots(4, 1, figsize=(16, 11), sharex=True)
    x = col('t')
    for k, (title, names) in enumerate((('linear v (m/s)', ['nav_vx', 'smoothed_vx', 'safety_vx', 'wheel_vx']),
                                        ('angular w (rad/s)', ['nav_wz', 'smoothed_wz', 'safety_wz', 'wheel_wz', 'imu_wz']),
                                        ('map->odom correction', ['map_odom_x', 'map_odom_y', 'map_odom_yaw']),
                                        ('message age (s)', ['age_scan', 'age_odom', 'age_imu', 'age_safety_status']))):
        for n in names:
            y = col(n)
            if np.isfinite(y).any():
                ax[k].plot(x, y, label=n, linewidth=0.8)
        ax[k].set_title(title); ax[k].grid(True)
        if ax[k].lines:
            ax[k].legend(loc='upper right', fontsize=8)
    for l in latch:
        for p in ax:
            p.axvline(l['at_s'], color='red', linestyle='--', linewidth=0.8)
    ax[-1].set_xlabel('s'); fig.tight_layout(); fig.savefig(out / 'timeline.png', dpi=90)
    print(json.dumps(summary, ensure_ascii=False))


if __name__ == '__main__':
    main()
