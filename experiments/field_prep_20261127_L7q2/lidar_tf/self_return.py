#!/usr/bin/env python3
"""LiDAR 필터를 풀면 새로 costmap 에 들어갈 수 있는 *로봇 몸체 자기 반사*를 찾는다.
방향별(빔 1° 묶음) 유효 거리가 base_footprint 기준 robot_radius 0.18 m 안에 드는 비율을 센다. 사용: self_return.py <bag>..."""
import sys, json, math
import numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
for bag in sys.argv[1:]:
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/scan']))
    n = tot = inside = near = 0; per = np.zeros(220); mins = []
    while r.has_next():
        _, raw, _ = r.read_next(); s = deserialize_message(raw, LaserScan); n += 1
        d = np.array(s.ranges); a = s.angle_min + np.arange(len(d)) * s.angle_increment
        ok = np.isfinite(d) & (d >= max(s.range_min, 0.02))
        x = 0.103 + d[ok] * np.cos(a[ok]); y = d[ok] * np.sin(a[ok]); rr = np.hypot(x, y)
        tot += int(ok.sum()); inside += int((rr <= 0.18).sum()); near += int((rr <= 0.30).sum()); mins.append(float(d[ok].min()) if ok.any() else np.nan)
        np.add.at(per, (np.degrees(a[ok][rr <= 0.18]) + 110).astype(int).clip(0, 219), 1)
    persistent = [int(i - 110) for i in np.nonzero(per > 0.5 * n)[0]]
    print(json.dumps({'bag': bag.split('limo_runs/')[1], 'scans': n, 'valid_points': tot, 'inside_robot_radius_0.18': inside, 'within_0.30': near,
                      'min_range_percentiles_m': {q: round(float(np.nanpercentile(mins, q)), 3) for q in (1, 50, 99)}, 'persistent_self_bearing_deg': persistent}, ensure_ascii=False))
