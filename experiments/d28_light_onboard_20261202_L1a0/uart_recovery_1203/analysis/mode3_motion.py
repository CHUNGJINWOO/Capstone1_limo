#!/usr/bin/env python3
"""control_mode=3 시각 전후의 바퀴 속도(/odom)·IMU 각속도·명령(/cmd_vel_nav,/cmd_vel_smoothed)을 0.5 s 구간 최댓값으로 본다. 사용: mode3_motion.py <db3>"""
import datetime
import sqlite3
import sys

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

db = sqlite3.connect('file:' + sys.argv[1] + '?mode=ro', uri=True)
T = {r[1]: (r[0], get_message(r[2])) for r in db.execute('select id,name,type from topics')}


def rows(name, a, b):
    if name not in T:
        return []
    i, c = T[name]
    return [(t / 1e9, deserialize_message(d, c)) for t, d in
            db.execute('select timestamp,data from messages where topic_id=? and timestamp between ? and ? order by timestamp', (i, int(a * 1e9), int(b * 1e9)))]


def peak(v):
    return None if not v else max(v, key=abs)


for hm in ('14:45:39', '14:55:41', '15:03:51', '15:10:16', '15:24:27'):
    t0 = datetime.datetime(2026, 12, 3, *map(int, hm.split(':'))).timestamp()
    print('== control_mode 3 부근', hm)
    od, im = rows('/odom', t0 - 4, t0 + 5), rows('/imu', t0 - 4, t0 + 5)
    cn, cs = rows('/cmd_vel_nav', t0 - 4, t0 + 5), rows('/cmd_vel_smoothed', t0 - 4, t0 + 5)
    k = -4.0
    while k < 5:
        s = lambda r: [m for t, m in r if t0 + k <= t < t0 + k + 0.5]
        fmt = lambda x: '   -  ' if x is None else f'{x:+.3f}'
        print(f'{k:+5.1f}s odom vx {fmt(peak([m.twist.twist.linear.x for m in s(od)]))} wz {fmt(peak([m.twist.twist.angular.z for m in s(od)]))}'
              f' | imu wz {fmt(peak([m.angular_velocity.z for m in s(im)]))} ax {fmt(peak([m.linear_acceleration.x for m in s(im)]))}'
              f' | cmd_nav {fmt(peak([m.linear.x for m in s(cn)]))} smoothed {fmt(peak([m.linear.x for m in s(cs)]))}')
        k += 0.5
fast = [(t, m.twist.twist.linear.x, m.twist.twist.angular.z) for t, m in rows('/odom', 0, 4e9) if abs(m.twist.twist.linear.x) > 0.2]
ep = []
for t, v, w in fast:
    if ep and t - ep[-1][1] < 2:
        ep[-1][1] = t
        ep[-1][2] = max(ep[-1][2], v, key=abs)
    else:
        ep.append([t, t, v])
print('== |vx|>0.2 m/s (소프트웨어 한도 0.15 초과) 구간')
for a, b, v in ep:
    print(datetime.datetime.fromtimestamp(a).strftime('%H:%M:%S.%f')[:10], f'{b - a:.1f}s peak {v:+.2f}')
