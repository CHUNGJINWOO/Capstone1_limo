#!/usr/bin/env python3
"""[d49 A1/A2] IMU 기울기 + 바퀴 이동거리로 '실제로 몇 cm 를 오르내렸는지' 추정(모든 지도 통과 기록, 읽기 전용).

원리
  로봇이 앞으로 v 로 가면서 앞이 θ 만큼 숙어 있으면, 로봇 기준점의 높이는 dz = −v·sin(θ)·dt 만큼 변한다.
  이것을 기울기 사건 구간에 대해 적분한 값이 그 구간의 순 높이 변화다. 단차(앞바퀴→뒷바퀴 순서로 내려감)는
  기울었다가 다시 평평해지고 순 높이 변화 ≈ 단 높이, 경사로는 기울기가 지속되고 순 높이 변화 ≈ 경사 길이×sin θ.
한계
  - IMU 가속도에는 충격·가감속이 섞인다. 필터 시간상수(tau)를 1 s·3 s 두 가지로 계산해 차이를 불확실도로 본다.
  - 휠 odom 거리는 바퀴가 헛돌면 과대다. 참값 측량이 아니다(줄자·수평계 실측 필요).
  - 기준(평지)은 그 기록의 첫 정지 구간이며, 그 자리가 기울어 있으면 적분에 편향이 생긴다. 그래서 사건 직전
    2 s 의 기울기를 그 사건의 기준으로 다시 뺀다.

사용: source /opt/ros/humble/setup.bash && /usr/bin/python3 -s -B step_events.py <출력 json(새)> <bag 폴더> [...]
"""
import glob
import json
import math
import sqlite3
import sys
import time
from pathlib import Path

import numpy as np
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'terrain'))
import data as D  # noqa: E402

ON, OFF = 2.0, 0.8      # 사건 시작·끝 기울기[deg]


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def read(bag):
    imu, odom, mo, ob = [], [], [], []
    errors = []
    for db in sorted(glob.glob(bag + '/*.db3'), key=lambda s: int(s.rsplit('_', 1)[1].split('.')[0])):
        c = sqlite3.connect(f'file:{db}?mode=ro&immutable=1', uri=True)
        try:
            names = {i: n for i, n in c.execute('select id,name from topics')}
            want = [i for i, n in names.items() if n in ('/imu', '/odom', '/tf')]
            q = f'select topic_id,data from messages where topic_id in ({",".join(map(str, want))}) order by id'
            for tid, d in c.execute(q):
                n = names[tid]
                if n == '/imu':
                    m = deserialize_message(d, Imu)
                    a, g = m.linear_acceleration, m.angular_velocity
                    imu.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, a.x, a.y, a.z, g.x, g.y, g.z))
                elif n == '/odom':
                    m = deserialize_message(d, Odometry)
                    odom.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y,
                                 yaw(m.pose.pose.orientation), m.twist.twist.linear.x, m.twist.twist.angular.z))
                else:
                    for tr in deserialize_message(d, TFMessage).transforms:
                        if tr.header.frame_id == 'odom':                # map→odom 과 짝이 되는 것은 /odom 이 아니라 TF odom→base(EKF)
                            ob.append((tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9, tr.transform.translation.x,
                                       tr.transform.translation.y, yaw(tr.transform.rotation)))
                        if tr.header.frame_id == 'map':
                            mo.append((tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9, tr.transform.translation.x,
                                       tr.transform.translation.y, yaw(tr.transform.rotation)))
        except sqlite3.DatabaseError as e:
            errors.append(f'{Path(db).name}: {e}')
        c.close()
    return np.array(imu), np.array(odom), np.array(mo), np.array(ob), errors


def tilt(imu, tau, level):
    est = D.UpEstimator(tau=tau)
    u = np.array([est.update(r[0], r[1:4], r[4:7]) for r in imu])
    d = u - level
    return -np.degrees(np.arcsin(np.clip(d[:, 0], -1, 1))), np.degrees(np.arcsin(np.clip(d[:, 1], -1, 1)))


def main(out, *bags):
    if Path(out).exists():
        sys.exit('출력이 이미 있음')
    report = []
    for bag in bags:
        imu, odom, mo, ob, errors = read(bag)
        if len(imu) < 500 or len(odom) < 200:
            report.append({'bag': bag, 'status': 'NO_DATA', 'imu': len(imu), 'odom': len(odom), 'errors': errors})
            continue
        t = imu[:, 0]
        v = np.interp(t, odom[:, 0], odom[:, 4])
        still = (np.abs(v) < 0.005) & (np.abs(np.interp(t, odom[:, 0], odom[:, 5])) < 0.01)
        idx = np.flatnonzero(still)[:300]
        level = imu[idx, 1:4].mean(0) if len(idx) >= 100 else imu[:200, 1:4].mean(0)
        level /= np.linalg.norm(level)
        pitch, roll = tilt(imu, 1.0, level)
        pitch3, _ = tilt(imu, 3.0, level)
        mag = np.hypot(pitch, roll)
        events, i = [], 0
        while i < len(t):
            if mag[i] <= ON:
                i += 1
                continue
            a = i
            while a > 0 and mag[a] > OFF and t[i] - t[a] < 8:
                a -= 1
            b = i
            while b < len(t) - 1 and (mag[b] > OFF or t[b] - t[i] < 0.3) and t[b] - t[i] < 15:
                b += 1
            i = b + 1
            seg = slice(a, b + 1)
            dt = np.gradient(t[seg])
            dist = float(np.sum(np.abs(v[seg]) * dt))
            before = (t >= t[a] - 2.0) & (t < t[a])
            rise = {}
            for name, p in (('tau1', pitch), ('tau3', pitch3)):
                base = float(np.median(p[before])) if before.sum() > 20 else 0.0
                rise[name] = round(float(-np.sum(v[seg] * np.sin(np.radians(p[seg] - base)) * dt)) * 1000, 1)
            peak = a + int(np.argmax(mag[seg]))
            e = {'time': time.strftime('%H:%M:%S', time.localtime(t[a])), 'duration_s': round(float(t[b] - t[a]), 1),
                 'distance_m': round(dist, 2), 'max_pitch_deg': round(float(pitch[seg][np.argmax(np.abs(pitch[seg]))]), 1),
                 'max_roll_deg': round(float(roll[seg][np.argmax(np.abs(roll[seg]))]), 1), 'height_change_mm': rise,
                 'mean_speed': round(float(np.mean(v[seg])), 3)}
            if len(mo) and len(ob):
                k = max(0, np.searchsorted(mo[:, 0], t[peak]) - 1)
                o = [np.interp(t[peak], ob[:, 0], ob[:, c]) for c in (1, 2)]
                h = float(np.interp(t[peak], ob[:, 0], np.unwrap(ob[:, 3])))
                mx, my, mh = mo[k, 1:4]
                c, s = math.cos(mh), math.sin(mh)
                e['map_xy'] = [round(float(mx + c * o[0] - s * o[1]), 2), round(float(my + s * o[0] + c * o[1]), 2)]
                e['map_heading_deg'] = round(math.degrees(math.remainder(mh + h, 2 * math.pi)))
            events.append(e)
        report.append({'bag': bag, 'status': 'OK', 'duration_s': round(float(t[-1] - t[0])), 'level_pitch_deg': round(math.degrees(math.asin(-level[0])), 2),
                       'distance_total_m': round(float(np.sum(np.abs(v) * np.gradient(t))), 1), 'events': events, 'errors': errors})
    Path(out).write_text(json.dumps(report, ensure_ascii=False, indent=1))
    for r in report:
        print('==', Path(r['bag']).parent.name, r['status'], r.get('distance_total_m'), 'm', len(r.get('events', [])), 'events', r['errors'][:1])
        for e in r.get('events', []):
            if e['distance_m'] > 0.05:
                print('  ', e['time'], e.get('map_xy'), 'hdg', e.get('map_heading_deg'), 'pitch', e['max_pitch_deg'], 'roll', e['max_roll_deg'],
                      'dist', e['distance_m'], 'dz_mm', e['height_change_mm'], 'v', e['mean_speed'])


if __name__ == '__main__':
    main(*sys.argv[1:])
