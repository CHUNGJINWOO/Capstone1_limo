#!/usr/bin/env python3
"""실차 rosbag 의 LaserScan·TF 를 그대로 읽어 점검한다(재생·노드 없음, 하드웨어 없음).

역할: /scan·/scan_slam 의 frame_id·각도·주기·시각 지연, /tf_static·/tf 의 부모-자식 관계와 값, 그리고 TF 를 합성해
  레이저·카메라·base_link 가 base_footprint 에서 어느 높이에 있는지 계산한다.
필요성: costmap 의 높이 필터 결함은 TF 합성 결과에 달려 있으므로 설정 파일이 아니라 실차가 실제로 발행한 값을 근거로 삼는다.
알고리즘: rosbag2_py 로 메시지를 순서대로 역직렬화 → 통계. TF 합성은 쿼터니언 → 4x4 행렬 곱.
단위: m, rad, s. 사용: bag_tf_scan_audit.py <bag 폴더> <출력 json>"""
import json, math, sys, collections
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

bag, out = sys.argv[1], sys.argv[2]
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
want = [t for t in ('/scan', '/scan_slam', '/tf', '/tf_static', '/depth_obstacles/points', '/depth_obstacles/clearing_points', '/collision_monitor/memory_points', '/odom', '/odom_nav2', '/camera/depth/points', '/camera/depth/camera_info') if t in types]
r.set_filter(rosbag2_py.StorageFilter(topics=want))
scan = collections.defaultdict(lambda: {'n': 0, 'frames': collections.Counter(), 'geom': collections.Counter(), 'lat': [], 't': [], 'finite': []})
cloud = collections.defaultdict(lambda: {'n': 0, 'frames': collections.Counter(), 'lat': []})
static, dyn = {}, collections.defaultdict(lambda: {'n': 0, 'z': [], 'lat': []})
odom = collections.defaultdict(lambda: collections.Counter())
cls = {t: get_message(types[t]) for t in want}
st = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9
while r.has_next():
    topic, raw, tn = r.read_next(); m = deserialize_message(raw, cls[topic]); tn *= 1e-9
    if types[topic] == 'sensor_msgs/msg/LaserScan':
        s = scan[topic]; s['n'] += 1; s['frames'][m.header.frame_id] += 1
        s['geom'][(round(m.angle_min, 4), round(m.angle_max, 4), len(m.ranges), round(m.range_min, 3), round(m.range_max, 2))] += 1
        s['lat'].append(tn - st(m.header)); s['t'].append(tn)
        a = np.array(m.ranges); s['finite'].append(int((np.isfinite(a) & (a >= max(m.range_min, 0.01)) & (a <= m.range_max)).sum()))
    elif topic in ('/tf', '/tf_static'):
        for t in m.transforms:
            k = (t.header.frame_id, t.child_frame_id); v = t.transform
            if topic == '/tf_static':
                static[k] = [v.translation.x, v.translation.y, v.translation.z, v.rotation.x, v.rotation.y, v.rotation.z, v.rotation.w]
            else:
                d = dyn[k]; d['n'] += 1; d['z'].append(v.translation.z); d['lat'].append(tn - st(t.header))
    elif types[topic] == 'nav_msgs/msg/Odometry':
        odom[topic][(m.header.frame_id, m.child_frame_id)] += 1
    else:
        c = cloud[topic]; c['n'] += 1; c['frames'][m.header.frame_id] += 1; c['lat'].append(tn - st(m.header))


def pct(a):
    return None if not a else {k: round(float(np.percentile(a, q)), 4) for k, q in (('p50', 50), ('p95', 95), ('max', 100))}


def mat(v):
    x, y, z, qx, qy, qz, qw = v
    M = np.eye(4)
    M[:3, :3] = [[1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
                 [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
                 [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]]
    M[:3, 3] = [x, y, z]
    return M


parent = {c: (p, v) for (p, c), v in static.items()}


def from_footprint(frame):
    M, f, chain = np.eye(4), frame, []
    while f != 'base_footprint':
        if f not in parent:
            return None
        p, v = parent[f]; M = mat(v) @ M; chain.append(f'{p}->{f}'); f = p
    return {'xyz': [round(float(a), 4) for a in M[:3, 3]], 'chain': chain[::-1]}


R = {'bag': bag, 'topics_present': want,
     'scan': {t: {'count': s['n'], 'frame_id': dict(s['frames']), 'geometry(angle_min,angle_max,n,range_min,range_max)': {str(k): v for k, v in s['geom'].most_common(3)},
                  'rate_hz': round((s['n'] - 1) / (s['t'][-1] - s['t'][0]), 2) if s['n'] > 1 else None, 'max_gap_s': round(float(np.max(np.diff(s['t']))), 3) if s['n'] > 1 else None,
                  'receive_minus_stamp_s': pct(s['lat']), 'valid_ranges_p50': int(np.median(s['finite']))} for t, s in scan.items()},
     'clouds': {t: {'count': c['n'], 'frame_id': dict(c['frames']), 'receive_minus_stamp_s': pct(c['lat'])} for t, c in cloud.items()},
     'odom': {t: {str(k): v for k, v in c.items()} for t, c in odom.items()},
     'tf_static': {f'{p}->{c}': [round(a, 5) for a in v] for (p, c), v in sorted(static.items())},
     'tf_dynamic': {f'{p}->{c}': {'count': d['n'], 'z_min_max': [round(min(d['z']), 4), round(max(d['z']), 4)], 'receive_minus_stamp_s': pct(d['lat'])} for (p, c), d in sorted(dyn.items())},
     'static_children_with_multiple_parents': [c for c, n in collections.Counter(c for _, c in static).items() if n > 1],
     'from_base_footprint': {f: from_footprint(f) for f in ('base_link', 'laser_link', 'laser_frame', 'camera_link', 'camera_depth_optical_frame', 'imu_link') if f in parent}}
open(out, 'w').write(json.dumps(R, ensure_ascii=False, indent=1))
print(json.dumps(R, ensure_ascii=False, indent=1))
