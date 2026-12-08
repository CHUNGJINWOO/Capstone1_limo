#!/usr/bin/env python3
"""bag 재생 결과(두 EKF 설정)를 '원 입력을 그대로 적분한 값'과 1 s 구간별로 비교해 운동 종류별로 묶는다.

학습 메모: 참값이 아니다. 같은 바퀴 vx·IMU wz를 단순 적분한 것과 얼마나 다른가(=필터가 더한 지연·넘침)를 본다. 실제 위치 정확도는 알 수 없다.
사용: motion_class.py <db3> <base.json> <noaccel.json>
"""
import bisect
import json
import math
import sqlite3
import sys

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

db = sqlite3.connect('file:' + sys.argv[1] + '?mode=ro', uri=True)
T = {r[1]: (r[0], get_message(r[2])) for r in db.execute('select id,name,type from topics')}
runs = {n: json.load(open(p))['rows'] for n, p in zip(('base', 'noaccel'), sys.argv[2:4])}
t0 = max(r[0][0] for r in runs.values()) + 1
t1 = min(r[-1][0] for r in runs.values()) - 1


def read(name, get):
    i, c = T[name]
    out = []
    for _, d in db.execute('select timestamp,data from messages where topic_id=? and timestamp between ? and ? order by timestamp',
                           (i, int((t0 - 2) * 1e9), int((t1 + 2) * 1e9))):
        m = deserialize_message(d, c)
        out.append((m.header.stamp.sec + m.header.stamp.nanosec / 1e9, get(m)))
    return out


od = read('/localization/odom_gated', lambda m: m.twist.twist.linear.x)
im = read('/localization/imu_gated', lambda m: m.angular_velocity.z)
ot, it = [r[0] for r in od], [r[0] for r in im]


def hold(rows, ts, t):
    return rows[max(0, bisect.bisect_right(ts, t) - 1)][1]


stats = {}
t = t0
while t + 1 <= t1:
    x = y = th = 0.0
    vs, ws = [], []
    for k in range(100):
        v, w = hold(od, ot, t + k * .01), hold(im, it, t + k * .01)
        x += v * math.cos(th + w * .005) * .01
        y += v * math.sin(th + w * .005) * .01
        th += w * .01
        vs.append(v)
        ws.append(w)
    gap = any(b - a > 0.3 for a, b in zip(ot[bisect.bisect_left(ot, t):bisect.bisect_right(ot, t + 1)], ot[bisect.bisect_left(ot, t) + 1:bisect.bisect_right(ot, t + 1)]))
    mv, mw, dv = sum(vs) / 100, sum(ws) / 100, sum(vs[-20:]) / 20 - sum(vs[:20]) / 20
    if gap:
        kind = None
    elif dv > .05:
        kind = '가속'
    elif dv < -.05:
        kind = '감속'
    elif abs(mv) < .005 and abs(mw) < .02:
        kind = '정지'
    elif mv > .08 and abs(mw) < .1:
        kind = '직진'
    elif abs(mv) < .03 and abs(mw) > .2:
        kind = '제자리 회전'
    else:
        kind = '곡선·기타'
    if kind:
        for n, rows in runs.items():
            rt = [r[0] for r in rows]
            a, b = rows[max(0, bisect.bisect_right(rt, t) - 1)], rows[max(0, bisect.bisect_right(rt, t + 1) - 1)]
            dx, dy = b[1] - a[1], b[2] - a[2]
            ex, ey = math.cos(a[3]) * dx + math.sin(a[3]) * dy, -math.sin(a[3]) * dx + math.cos(a[3]) * dy
            eth = math.atan2(math.sin(b[3] - a[3] - th), math.cos(b[3] - a[3] - th))
            stats.setdefault(kind, {}).setdefault(n, []).append((math.hypot(ex - x, ey - y), abs(eth)))
    t += 1
print(f'구간 {t0:.0f}..{t1:.0f} ({t1 - t0:.0f} s), 1 s 창, 원 입력 적분 대비 차이')
for kind, d in stats.items():
    line = [f'{kind:8s} n={len(d["base"]):4d}']
    for n in runs:
        p = sorted(v[0] for v in d[n])
        q = sorted(v[1] for v in d[n])
        line.append(f'{n}: 위치 중앙 {p[len(p)//2]*1000:5.1f} p95 {p[int(len(p)*.95)]*1000:5.1f} 최대 {p[-1]*1000:5.1f} mm, yaw p95 {q[int(len(q)*.95)]:.3f} rad')
    print(' | '.join(line))
