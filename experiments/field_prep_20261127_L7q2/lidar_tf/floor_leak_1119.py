#!/usr/bin/env python3
"""11/19 실차 bag 의 *필터 통과* Depth 점이 11/13 에 관측한 바닥 평면(배포 TF 기준 z=0.1045x-0.0073y-0.171) 위에 있는지 센다.
바닥이 새어 장애물이 됐다면 x≳1.9 m 에서 이 평면 ±3 cm 에 점이 몰린다. 점군은 카메라 광학 프레임 → TF(정적+동적, bag 값)로 base_footprint 변환.
한계: 원시 점군이 없어(필터 결과만 기록) 바닥 전체 비율은 알 수 없다. 사용: floor_leak_1119.py <bag> <json>"""
import json, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs_py import point_cloud2

r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
r.set_filter(rosbag2_py.StorageFilter(topics=['/tf', '/tf_static', '/depth_obstacles/points']))


def mat(v):
    t, q = v.translation, v.rotation; x, y, z, w = q.x, q.y, q.z, q.w
    M = np.eye(4); M[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    M[:3, 3] = [t.x, t.y, t.z]; return M


tf = {}; n = tot = near = far = far_floor = 0; xs = []
while r.has_next():
    topic, raw, _ = r.read_next(); m = deserialize_message(raw, get_message(types[topic]))
    if topic.startswith('/tf'):
        for t in m.transforms:
            tf[t.child_frame_id] = (t.header.frame_id, mat(t.transform))
        continue
    f, M, ok = m.header.frame_id, np.eye(4), True
    while f != 'base_footprint':
        if f not in tf:
            ok = False; break
        p, T = tf[f]; M = T @ M; f = p
    if not ok:
        continue
    a = point_cloud2.read_points(m, field_names=('x', 'y', 'z'), skip_nans=True)
    P = np.c_[a['x'], a['y'], a['z']]
    if not len(P):
        continue
    B = P @ M[:3, :3].T + M[:3, 3]; n += 1; tot += len(B)
    res = B[:, 2] - (0.1045 * B[:, 0] - 0.0073 * B[:, 1] - 0.1712)
    F = B[:, 0] >= 1.9; far += int(F.sum()); far_floor += int((F & (np.abs(res) < 0.03)).sum()); near += int((~F).sum())
    xs += B[::20, 0].tolist()
out = {'clouds': n, 'filtered_points': tot, 'points_x_lt_1.9': near, 'points_x_ge_1.9': far, 'x_ge_1.9_on_1113_floor_plane(±3cm)': far_floor,
       'fraction_of_far_points_on_floor_plane': round(far_floor / max(far, 1), 3), 'x_percentiles': {q: round(float(np.percentile(xs, q)), 2) for q in (5, 25, 50, 75, 95)}}
open(sys.argv[2], 'w').write(json.dumps(out, indent=1)); print(json.dumps(out))
