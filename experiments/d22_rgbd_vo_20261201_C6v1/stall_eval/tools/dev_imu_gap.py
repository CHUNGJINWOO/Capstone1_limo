#!/usr/bin/env python3
"""[12-01] 개발 기록의 IMU 공백 > 0.38 s(후보의 IMU 시한) 횟수·시간. header stamp 와 수신 시각 둘 다. 읽기 전용.
사용(저장소 루트, ROS source 뒤): python3 -s -B <이 파일>"""
import sys
from multiprocessing import Pool
from pathlib import Path
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu
sys.path.insert(0, str(Path(__file__).parent))
import dev_signals as S


def one(path):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/imu']))
    a, b = [], []
    while r.has_next():
        _, raw, ts = r.read_next()
        h = deserialize_message(raw, Imu).header.stamp
        a.append(h.sec + h.nanosec * 1e-9)
        b.append(ts * 1e-9)
    out = [path]
    for t in (np.sort(a), np.sort(b)):
        g = np.diff(t)
        out.append(None if len(t) < 10 else (float(t[-1] - t[0]), int((g > 0.38).sum()), float(np.sum(g[g > 0.38] - 0.38)), float(g.max())))
    return out


if __name__ == '__main__':
    with Pool(4) as p:
        res = p.map(one, S.DEV, chunksize=1)
    for k, name in ((1, 'header stamp'), (2, '수신 시각')):
        v = [r[k] for r in res if r[k]]
        print(name, '기록 %d, %.2f h, >0.38 s %d회, 초과 합 %.1f s, 최대 %.2f s' % (len(v), sum(x[0] for x in v) / 3600, sum(x[1] for x in v), sum(x[2] for x in v), max(x[3] for x in v)))
        for r in res:
            if r[k] and r[k][1]:
                print('   %-45s %d회 / %.0f s, 최대 %.2f' % (r[0][-45:], r[k][1], r[k][0], r[k][3]))
