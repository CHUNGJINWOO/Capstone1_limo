#!/usr/bin/env python3
"""costmap 치명 셀과 실차 LiDAR 끝점의 *위치* 일치를 센다(셀 수만으로 판정하지 않기 위한 검사).

알고리즘: bag 의 /tf·/tf_static 으로 오프라인 TF 버퍼를 만들고 각 /scan 을 그 stamp 의 odom←laser_link 로 옮긴다.
각 costmap 표본(시각 T)에 대해 [T-1.0 s, T] 스캔의 끝점(센서에서 0.05~3.0 m, costmap 창 안)을 기준 점으로 삼아
  precision = 치명 셀 중 0.10 m 안에 최근 끝점이 있는 비율(낮으면 유령·미해제 표시)
  recall    = 최근 0.3 s 끝점 셀 중 0.075 m 안에 치명 셀이 있는 비율(낮으면 장애물 누락)
  offset    = 치명 셀 중심에서 가장 가까운 끝점까지 거리의 중앙값(좌표 어긋남 탐지)
  mirrored  = 끝점을 y 반전·x 에 레이저 오프셋 미적용으로 만든 *틀린* 기준에 대한 recall(검사의 변별력 확인용)
한계: 기준이 같은 LiDAR 이므로 센서 자체의 오차(스케일·장착 yaw)는 검출하지 못한다. 줄자·알려진 위치 장애물 대조가 필요하다.
사용: pos_compare.py <bag> <결과 폴더>"""
import json, math, sys
import numpy as np
import rosbag2_py, rclpy
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer


class cKDTree:
    """설치된 scipy 가 NumPy 2 와 맞지 않아 쓰는 작은 최근접 거리 계산(전수 비교, 점 수 수천 개)."""

    def __init__(self, pts):
        self.p = np.asarray(pts, float)

    def query(self, q):
        q = np.asarray(q, float); best = np.full(len(q), np.inf)
        for i in range(0, len(q), 512):
            d = q[i:i + 512, None, :] - self.p[None, :, :]
            best[i:i + 512] = np.sqrt((d ** 2).sum(-1).min(1))
        return best, None

bag, res_dir = sys.argv[1:3]
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
r.set_filter(rosbag2_py.StorageFilter(topics=['/tf', '/tf_static', '/scan']))
buf = Buffer(cache_time=Duration(seconds=3600)); scans = []
while r.has_next():
    topic, raw, _ = r.read_next(); m = deserialize_message(raw, get_message(types[topic]))
    if topic == '/scan':
        scans.append(m)
    else:
        for t in m.transforms:
            (buf.set_transform_static if topic == '/tf_static' else buf.set_transform)(t, 'bag')
E = []                                        # (stamp, 올바른 끝점, 틀린 기준 끝점)
for s in scans:
    st = Time.from_msg(s.header.stamp)
    try:
        t = buf.lookup_transform('odom', s.header.frame_id, st); tb = buf.lookup_transform('odom', 'base_footprint', st)
    except Exception:
        continue
    a = s.angle_min + np.arange(len(s.ranges)) * s.angle_increment; d = np.array(s.ranges)
    ok = np.isfinite(d) & (d >= 0.05) & (d <= 3.0)

    def world(tr, ang):
        q = tr.transform.rotation; yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return np.c_[tr.transform.translation.x + d[ok] * np.cos(ang[ok] + yaw), tr.transform.translation.y + d[ok] * np.sin(ang[ok] + yaw)]
    q = t.transform.rotation; yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    full = np.where(np.isfinite(d) & (d >= s.range_min), d, np.inf)
    E.append((s.header.stamp.sec + s.header.stamp.nanosec * 1e-9, world(t, a), world(tb, -a), (t.transform.translation.x, t.transform.translation.y, yaw, a.copy(), full)))
stamps = np.array([e[0] for e in E])
OUT = {}
for v in ('deployed', 'c2', 'c1'):
    z = np.load(f'{res_dir}/{v}.npz'); rows = []
    for i, (T, res, ox, oy, w, h) in enumerate(z['meta']):
        g = z[f'g{i}'].reshape(int(h), int(w)); iy, ix = np.nonzero(g == 100)
        L = np.c_[ox + (ix + 0.5) * res, oy + (iy + 0.5) * res]
        recent = np.nonzero((stamps <= T) & (stamps > T - 1.0))[0]
        if len(recent) < 5:
            continue
        inside = lambda P: P[(P[:, 0] >= ox + 0.05) & (P[:, 0] < ox + w * res - 0.05) & (P[:, 1] >= oy + 0.05) & (P[:, 1] < oy + h * res - 0.05)]
        P1 = inside(np.vstack([E[k][1] for k in recent]))
        fresh = [k for k in recent if stamps[k] > T - 0.5 and stamps[k] <= T - 0.2] or list(recent[-3:])
        P2 = inside(np.vstack([E[k][1] for k in fresh])); W2 = inside(np.vstack([E[k][2] for k in fresh]))
        if not len(P2):
            continue
        row = {'lethal': len(L), 'endpoint_points': len(P2)}
        if len(L):
            dl, _ = cKDTree(P1).query(L); tl = cKDTree(L)
            cells = lambda P: np.unique(np.floor((P - [ox, oy]) / res).astype(int), axis=0) * res + [ox, oy] + res / 2
            # 최근 끝점이 없는 치명 셀의 분류(마지막 스캔 기준): 시야 밖 / 가려짐 / 광선이 지나갔는데 남음(유령)
            lx, ly, lyaw, ang, rng = E[recent[-1]][3]
            U = L[dl > 0.10]
            cls = {'out_of_fov': 0, 'occluded': 0, 'seen_free(ghost)': 0, 'beyond_clear_range': 0}
            for cx, cy in U:
                dist = math.hypot(cx - lx, cy - ly); b = (math.atan2(cy - ly, cx - lx) - lyaw + math.pi) % (2 * math.pi) - math.pi
                if b < ang[0] - 0.02 or b > ang[-1] + 0.02:
                    cls['out_of_fov'] += 1; continue
                idx = np.nonzero(np.abs(ang - b) <= math.atan2(0.04, max(dist, 0.05)))[0]
                if dist > 4.0:
                    cls['beyond_clear_range'] += 1
                elif idx.size and np.any(np.isfinite(rng[idx])) and np.min(rng[idx]) > dist + 0.10:
                    cls['seen_free(ghost)'] += 1
                else:
                    cls['occluded'] += 1
            row.update({'u_' + k: v / max(len(L), 1) for k, v in cls.items()})
            row.update(precision=float((dl <= 0.10).mean()), offset_med=float(np.median(dl)),
                       recall=float((tl.query(cells(P2))[0] <= 0.075).mean()), mirrored_recall=float((tl.query(cells(W2))[0] <= 0.075).mean()) if len(W2) else None)
        else:
            row.update(precision=None, offset_med=None, recall=0.0, mirrored_recall=0.0)
        rows.append(row)
    med = lambda k: (lambda a: None if not a else round(float(np.median(a)), 3))([x[k] for x in rows if x.get(k) is not None])
    OUT[v] = {'samples': len(rows), 'lethal_median': med('lethal'), 'precision_median': med('precision'), 'recall_median': med('recall'), 'offset_median_m': med('offset_med'),
              'mirrored_recall_median(틀린 기준)': med('mirrored_recall'), 'recall_min': None if not rows else round(min(x['recall'] for x in rows), 3),
              '최근 끝점 없는 치명 셀의 비율(전체 대비 평균)': {k: round(float(np.mean([x['u_' + k] for x in rows if 'u_' + k in x] or [0])), 3) for k in ('out_of_fov', 'occluded', 'seen_free(ghost)', 'beyond_clear_range')}}
json.dump(OUT, open(f'{res_dir}/position_compare.json', 'w'), ensure_ascii=False, indent=1)
print(json.dumps(OUT, ensure_ascii=False, indent=1))
