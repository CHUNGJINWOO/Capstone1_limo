#!/usr/bin/env python3
"""bag의 /odom·/imu와 관문 통과 토픽의 공백(>0.3 s)을 stamp·수신 시각으로 비교한다. 사용: gated_gaps.py <db3>"""
import sqlite3
import sys
import time

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

db = sqlite3.connect('file:' + sys.argv[1] + '?mode=ro', uri=True)
topics = {n: (i, t) for i, n, t in db.execute('select id,name,type from topics')}
data = {}
for name in ('/odom', '/imu', '/localization/odom_gated', '/localization/imu_gated'):
    i, t = topics[name]
    cls = get_message(t)
    rows = []
    for rx, raw in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (i,)):
        h = deserialize_message(raw, cls).header.stamp
        rows.append((rx / 1e9, h.sec + h.nanosec / 1e9))
    data[name] = rows
    st = [r[1] for r in rows]
    gaps = [(time.strftime('%H:%M:%S', time.localtime(a)), round(b - a, 2)) for a, b in zip(st, st[1:]) if b - a > 0.3]
    rg = [b[0] - a[0] for a, b in zip(rows, rows[1:])]
    print(name, 'n', len(rows), 'stamp gaps>0.3s', gaps, 'max rx gap excluding stamp gaps', round(sorted(rg)[-len(gaps) - 1], 3))
