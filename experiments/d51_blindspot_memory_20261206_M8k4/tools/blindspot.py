#!/usr/bin/env python3
"""[d51] 전방 정지 구역의 센서 관측 한계: 깊이 화면 경계, LiDAR 평면, 거리별 최저 가시 높이, 결측과의 구분.

학습 메모
  * 깊이: 화면의 네 변을 지나는 광선 밖은 '기하학적 사각'이다. 화면 안인데 값이 0 인 것은 '측정 결측'으로 따로 센다.
  * 장착값은 기록의 /tf_static(드라이버·launch 가 선언한 값)과 camera_info(공장값)이며 우리가 교정·실측한 값이 아니다.
  * LiDAR 는 한 평면(base_footprint 위 0.126 m, TF 값)만 본다. 그보다 낮은 물체는 거리와 무관하게 안 보인다.
  * 사용: source /opt/ros/humble/setup.bash && /usr/bin/python3 -B blindspot.py <새 결과.json>
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'experiments/d50_terrain_followup_20261206_F3q8/tools'))

ZONE_X, ZONE_Y = 0.40, 0.18          # collision_monitor PolygonStop(배포 설정)
FRONT_X = 0.161                      # 차체 앞끝(기억 노드 body_rect 값, 실측 아님)
LIDAR_X, LIDAR_Z = 0.103, 0.126      # base_footprint 기준(TF 값)
SPEED = 0.14


def geometry(cam_x, cam_y, cam_h, down_deg, half_left_deg, half_right_deg):
    slope = math.tan(math.radians(down_deg))
    def zmin(x):
        return max(0.0, cam_h - slope * (x - cam_x))
    def leave(h):
        return cam_x + (cam_h - h) / slope
    return {'min_visible_height_mm': {f'{x:.2f}': round(zmin(x) * 1000, 1) for x in (0.20, 0.25, 0.30, 0.35, 0.40, 0.45, 0.50, 0.55, 0.60)},
            'objects': {f'{h}mm': {'leaves_view_x_m': round(leave(h / 1000), 3),
                                   'depth_visible_inside_zone_m': round(max(0.0, ZONE_X - leave(h / 1000)), 3),
                                   'time_visible_inside_zone_s': round(max(0.0, ZONE_X - leave(h / 1000)) / SPEED, 2),
                                   'lidar_plane_hits': h / 1000 > LIDAR_Z,
                                   'gap_front_to_leave_m': round(leave(h / 1000) - FRONT_X, 3)}
                        for h in (25, 30, 50, 70, 80, 100, 120, 130, 200)},
            'lateral_visible_y_m': {f'{x:.2f}': [round(cam_y - (x - cam_x) * math.tan(math.radians(half_right_deg)), 3),
                                                 round(cam_y + (x - cam_x) * math.tan(math.radians(half_left_deg)), 3)] for x in (0.20, 0.30, 0.40)}}


def main(out):
    if Path(out).exists():
        sys.exit('출력이 이미 있음')
    import ground_state as G
    result = {}
    recs = {n: G.load(n) for n in ('west2', 'manual9', 'manual4')}
    r = recs['west2']
    w, h = r.meta['width'], r.meta['height']
    bottom = r.cam_R @ np.array([0.0, (h - 1 - r.cy) / r.fy, 1.0])
    down = math.degrees(math.atan2(-bottom[2], bottom[0]))
    left, right = math.degrees(math.atan(r.cx / r.fx)), math.degrees(math.atan((w - 1 - r.cx) / r.fx))
    cam = (float(r.cam_t[0]), float(r.cam_t[1]), float(r.cam_t[2]))
    result['camera'] = {'frame': r.meta['camera_frame'], 'fx': round(r.fx, 2), 'fy': round(r.fy, 2), 'cx': round(r.cx, 2), 'cy': round(r.cy, 2),
                        'size': [w, h], 'xyz_base_footprint_m': [round(v, 4) for v in cam], 'bottom_edge_down_deg': round(down, 2),
                        'half_fov_left_right_deg': [round(left, 1), round(right, 1)], 'source': '/tf_static + camera_info (교정·실측 아님)'}
    result['lidar'] = {'xyz_m': [LIDAR_X, 0.0, LIDAR_Z], 'scan_angle_deg': [-110, 110], 'source': '/tf_static, /scan 헤더(실측 아님)'}
    result['nominal'] = geometry(*cam, down, left, right)
    # 실측 전 불확실도: 카메라 높이 ±15 mm, 아래 방향 각 ±2°(장착 오차 또는 차체 앞뒤 기울기)
    result['sensitivity_min_height_at_0.40_mm'] = {f'dh{dh:+d}mm_dpitch{dp:+d}deg': geometry(cam[0], cam[1], cam[2] + dh / 1000, down + dp, left, right)['min_visible_height_mm']['0.40']
                                                    for dh in (-15, 0, 15) for dp in (-2, 0, 2)}
    result['bottom_rows_valid_pct'] = {}
    for name, rec in recs.items():
        d = np.asarray(rec.depth[::10])
        rows = {f'row{int(i * rec.meta["stride"])}': round(float((d[:, i, :] > 0).mean()) * 100, 1) for i in (199, 196, 190, 180, 160, 140, 120)}
        result['bottom_rows_valid_pct'][name] = {'frames': len(d), **rows}
    # 배포 노드가 실제로 낸 원본 장애물 점의 아래 경계(12-05 18:36 회차)
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    bag = ROOT / 'local_data/field_video/field1205_eod/limo/capstone_rec/out/field1205_b10_bag_183622/bag'
    rd = rosbag2_py.SequentialReader()
    rd.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    rd.set_filter(rosbag2_py.StorageFilter(topics=['/depth_obstacles/points']))
    angles, frames, near_x, in_zone = [], 0, [], []
    while rd.has_next():
        _, raw, _ns = rd.read_next()
        m = deserialize_message(raw, PointCloud2)
        p = np.array([[q[0], q[1], q[2]] for q in point_cloud2.read_points(m, field_names=('x', 'y', 'z'), skip_nans=True)], float).reshape(-1, 3)
        frames += 1
        if not len(p):
            continue
        ahead = p[p[:, 0] > cam[0] + 0.05]
        angles.append(np.degrees(np.arctan2(cam[2] - ahead[:, 2], ahead[:, 0] - cam[0])))
        near_x.append(float(p[:, 0].min()))
        z = p[(p[:, 0] <= ZONE_X) & (np.abs(p[:, 1]) <= ZONE_Y)]
        in_zone.extend(z[:, 2].tolist())
    a = np.concatenate(angles)
    result['deployed_points_b10'] = {'frames': frames, 'points': int(a.size), 'down_angle_deg_p99.9_max': [round(float(np.percentile(a, 99.9)), 2), round(float(a.max()), 2)],
                                     'nearest_x_m': round(min(near_x), 3), 'points_in_stop_zone': len(in_zone),
                                     'stop_zone_point_height_mm_min_median': [round(min(in_zone) * 1000, 1), round(float(np.median(in_zone)) * 1000, 1)] if in_zone else None}
    with open(out, 'x') as f:
        json.dump(result, f, indent=1, ensure_ascii=False)
    print(json.dumps(result, indent=1, ensure_ascii=False))


if __name__ == '__main__':
    main(sys.argv[1])
