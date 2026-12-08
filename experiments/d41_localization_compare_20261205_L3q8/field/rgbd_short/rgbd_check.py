#!/usr/bin/env python3
"""RGB-D 짧은 기록의 점검(원본 읽기만). 사용(ROS setup 셸): rgbd_check.py <기록 폴더> <새 출력 json>

학습 메모
  * 프레임 누락은 header 시각 간격이 중앙값의 1.5배를 넘는 틈에서 추정한다. 발행 자체가 느린 것과 기록 누락을 구분하지 못한다.
  * 지연 = bag 수신 시각 - header 시각. 같은 컴퓨터에서 기록했을 때만 뜻이 있다.
  * 컬러-깊이 동기: 각 깊이 장면에 가장 가까운 컬러 header 시각 차이.
"""
import json
import sys
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

sys.dont_write_bytecode = True
H = Path(__file__).resolve().parent
sys.path.insert(0, str(H))
from rgbd_record import load_topics  # noqa: E402


def check(folder):
    bag = Path(folder) / 'bag'
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    stamps, recv, shapes = {}, {}, {}
    while r.has_next():
        t, d, ts = r.read_next()
        recv.setdefault(t, []).append(ts * 1e-9)
        if types[t] in ('sensor_msgs/msg/Image', 'sensor_msgs/msg/CameraInfo', 'sensor_msgs/msg/Imu', 'nav_msgs/msg/Odometry', 'sensor_msgs/msg/LaserScan'):
            m = deserialize_message(d, get_message(types[t]))
            stamps.setdefault(t, []).append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
            if types[t] == 'sensor_msgs/msg/Image':
                shapes[t] = [m.width, m.height, m.encoding]
    out, fail = {}, []
    for t, req in load_topics(H / 'topics_rgbd.txt'):
        n = len(recv.get(t, []))
        o = dict(count=n, required=req)
        if req and not n:
            fail.append(t)
        s = np.array(stamps.get(t, []))
        if len(s) > 2:
            gap = np.diff(s)
            med = float(np.median(gap))
            lag = np.array(recv[t]) - s
            o.update(hz=round(1 / med, 1) if med > 0 else None, missing_estimate=int(sum(max(0, round(g / med) - 1) for g in gap if med > 0 and g > 1.5 * med)),
                     max_gap_s=round(float(gap.max()), 3), non_monotonic=int((gap <= 0).sum()), lag_ms_p50_p95=[round(float(q) * 1000, 1) for q in np.percentile(lag, (50, 95))])
        if t in shapes:
            o['image'] = shapes[t]
        out[t] = o
    sync = None
    c, d = np.sort(stamps.get('/camera/color/image_raw', [])), np.array(stamps.get('/camera/depth/image_raw', []))
    if len(c) and len(d):
        i = np.clip(np.searchsorted(c, d), 1, len(c) - 1) if len(c) > 1 else np.zeros(len(d), int)
        dt = np.minimum(np.abs(c[i] - d), np.abs(c[np.maximum(i - 1, 0)] - d))
        sync = dict(pairs=len(d), dt_ms_p50_p95=[round(float(q) * 1000, 1) for q in np.percentile(dt, (50, 95))], frac_within_20ms=round(float((dt <= .02).mean()), 3))
    mon = [json.loads(x) for x in (Path(folder) / 'monitor.jsonl').read_text().splitlines()]
    cpu = [x['cpu_pct'] for x in mon[1:]]
    return dict(session=json.loads((Path(folder) / 'session.json').read_text()), missing_required=fail, ok=not fail and bool(sync), topics=out,
                color_depth_sync=sync, cpu_pct_p50_max=[round(float(np.median(cpu)), 1), max(cpu)] if cpu else None,
                bag_bytes=sum(p.stat().st_size for p in bag.glob('*')))


if __name__ == '__main__':
    res = check(sys.argv[1])
    with open(sys.argv[2], 'x') as f:
        json.dump(res, f, indent=1)
    print(json.dumps(res, indent=1))
    raise SystemExit(0 if res['ok'] else 1)
