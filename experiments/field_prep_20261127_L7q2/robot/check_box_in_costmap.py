#!/usr/bin/env python3
"""잠금 시험 bag 에서, 줄자로 잰 위치의 상자가 local costmap 에 치명 셀로 반영됐는지 확인한다(읽기 전용, 분석만).

역할: 치명 셀 '수'가 아니라 알려진 실제 위치와의 일치를 본다. LiDAR 끝점과 Depth 장애물 점도 같은 위치에서 센다.
알고리즘: bag 의 /tf·/tf_static 으로 오프라인 TF → 각 costmap 시각에 base_footprint 기준 (x, y) 를 costmap 좌표계로 옮겨
  반경 안의 치명(100) 셀과 가장 가까운 치명 셀 거리를 구한다. 마지막 --last 개 costmap 중 비율로 판정한다.
좌표: base_footprint (x 전방, y 좌) [m] — 로봇 회전 중심(바퀴 4개의 중앙) 바닥에서 상자의 *가까운 면 중앙*까지 잰다.
필요한 기록 토픽: /local_costmap/costmap /scan /tf /tf_static (선택: /depth_obstacles/points)
사용: check_box_in_costmap.py <bag> --box 1.0 0.3 [--radius 0.15] [--last 20] [--json out.json]
종료 코드: 0 반영됨, 1 반영 안 됨, 2 기록 부족."""
import argparse, json, math, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rclpy.duration import Duration
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message
from tf2_ros import Buffer

ap = argparse.ArgumentParser(); ap.add_argument('bag'); ap.add_argument('--box', nargs=2, type=float, required=True); ap.add_argument('--radius', type=float, default=0.15)
ap.add_argument('--last', type=int, default=20); ap.add_argument('--json'); ap.add_argument('--costmap', default='/local_costmap/costmap'); a = ap.parse_args()
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
need = [a.costmap, '/scan', '/tf', '/tf_static']
missing = [t for t in need if t not in types]
if missing:
    print('기록 부족:', missing); sys.exit(2)
r.set_filter(rosbag2_py.StorageFilter(topics=need + [t for t in ('/depth_obstacles/points',) if t in types]))
buf = Buffer(cache_time=Duration(seconds=3600)); maps, scans, depth = [], [], []
while r.has_next():
    topic, raw, _ = r.read_next(); m = deserialize_message(raw, get_message(types[topic]))
    if topic in ('/tf', '/tf_static'):
        for t in m.transforms:
            (buf.set_transform_static if topic == '/tf_static' else buf.set_transform)(t, 'bag')
    elif topic == a.costmap:
        maps.append(m)
    elif topic == '/scan':
        scans.append(m)
    else:
        depth.append(m)
st = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9


def lookup(target, source, stamp):
    try:
        t = buf.lookup_transform(target, source, Time.from_msg(stamp))
    except Exception:
        try:
            t = buf.lookup_transform(target, source, Time())
        except Exception:
            return None
    q, p = t.transform.rotation, t.transform.translation; x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return R, np.array([p.x, p.y, p.z])


rows = []
for m in maps[-a.last:]:
    frame = m.header.frame_id; T = lookup(frame, 'base_footprint', m.header.stamp)
    if T is None:
        continue
    c = (T[0] @ np.array([a.box[0], a.box[1], 0.0]) + T[1])[:2]
    res, ox, oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
    g = np.array(m.data, np.int16).reshape(m.info.height, m.info.width); iy, ix = np.nonzero(g == 100)
    d = np.hypot(ox + (ix + 0.5) * res - c[0], oy + (iy + 0.5) * res - c[1])
    recent = [s for s in scans if 0 <= st(m.header) - st(s.header) <= 0.5]
    near_scan = 0
    for s in recent[-3:]:
        S = lookup(frame, s.header.frame_id, s.header.stamp)
        if S is None:
            continue
        ang = s.angle_min + np.arange(len(s.ranges)) * s.angle_increment; rr = np.array(s.ranges); ok = np.isfinite(rr) & (rr >= s.range_min)
        P = np.c_[rr[ok] * np.cos(ang[ok]), rr[ok] * np.sin(ang[ok]), np.zeros(ok.sum())] @ S[0].T + S[1]
        near_scan = max(near_scan, int((np.hypot(P[:, 0] - c[0], P[:, 1] - c[1]) <= a.radius).sum()))
    near_depth = None
    dr = [s for s in depth if 0 <= st(m.header) - st(s.header) <= 1.0]
    if dr:
        from sensor_msgs_py import point_cloud2
        s = dr[-1]; D = lookup(frame, s.header.frame_id, s.header.stamp)
        if D is not None:
            q = point_cloud2.read_points(s, field_names=('x', 'y', 'z'), skip_nans=True); P = np.c_[q['x'], q['y'], q['z']] @ D[0].T + D[1]
            near_depth = int((np.hypot(P[:, 0] - c[0], P[:, 1] - c[1]) <= a.radius).sum())
    rows.append({'lethal_in_radius': int((d <= a.radius).sum()), 'nearest_lethal_m': None if not len(d) else round(float(d.min()), 3), 'scan_points_in_radius': near_scan, 'depth_points_in_radius': near_depth})
if len(rows) < max(3, a.last // 4):
    print(f'기록 부족: 판정 가능한 costmap {len(rows)}개'); sys.exit(2)
frac = lambda k: sum(1 for x in rows if x[k]) / len(rows)
med = lambda k: (lambda v: None if not v else float(np.median(v)))([x[k] for x in rows if x[k] is not None])
out = {'box_base_footprint_m': a.box, 'radius_m': a.radius, 'costmaps': len(rows), 'fraction_costmaps_with_lethal': round(frac('lethal_in_radius'), 3),
       'lethal_cells_median': med('lethal_in_radius'), 'nearest_lethal_median_m': med('nearest_lethal_m'), 'scan_points_median': med('scan_points_in_radius'), 'depth_points_median': med('depth_points_in_radius')}
out['reflected'] = out['fraction_costmaps_with_lethal'] >= 0.9
print(json.dumps(out, ensure_ascii=False, indent=1))
if a.json:
    open(a.json, 'w').write(json.dumps(out, ensure_ascii=False, indent=1))
sys.exit(0 if out['reflected'] else 1)
