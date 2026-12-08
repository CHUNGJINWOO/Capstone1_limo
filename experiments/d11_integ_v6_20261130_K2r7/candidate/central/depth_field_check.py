#!/usr/bin/env python3
"""Depth 무이동 점검(Claude-05, 2026-11-30). 노트북(Central domain)에서 도는 **구독 전용** 도구다. 명령을 내지 않는다.

[무엇을 재나] --seconds 동안
  - 점군(/camera/depth/points)·필터 장애물 점(/depth_obstacles/points) 수신 주기, 점군 나이(수신 시각 − 영상 시각)
  - 필터 상태 코드(/auto_mapping/depth_status)
  - 바닥 평면: base_footprint 기준 앞 0.5~1.5 m, 좌우 0.4 m의 낮은 점에 평면 z = a·x + b·y + c를 맞춘다.
    c(바닥 높이)가 0에서 크게 벗어나거나 기울기가 크면 카메라 TF(높이·각도)가 실제와 다르다는 뜻이다.
    → 바닥이 장애물로 찍히거나 낮은 장애물을 놓친다.
  - 앞쪽 장애물 띠(높이 0.025~0.35 m, x 0.2~2.0 m, |y| 0.6 m)의 점 비율과 가장 가까운 거리
  - local costmap의 앞쪽(x 0.3~1.5 m, |y| 0.4 m) 점유 칸 수
[사용] 빈 바닥:  python3 depth_field_check.py --out empty.json
       낮은 물체(0.05~0.10 m)를 앞 0.6~1.0 m에 놓고:  python3 depth_field_check.py --out object.json
       sim에서는 --sim-time.
[판정] 점군을 하나도 받지 못하면 UNCERTAIN(통과 아님). 나머지는 값을 보고 사람이 판단하며, 아래 flags는 확인할 곳을 알려 준다.
실차의 '나이'에는 LIMO와 노트북의 시계 차이가 섞인다(Chrony 상태와 함께 본다).
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def analyse(body):
    """body: Nx3, base_footprint 좌표의 유효 점. 바닥 평면과 앞쪽 장애물 띠를 요약한다(ROS 없이 시험 가능)."""
    x, y, z = body[:, 0], body[:, 1], body[:, 2]
    out = {'points': int(len(body))}
    region = (x > 0.5) & (x < 1.5) & (np.abs(y) < 0.4) & (z > -0.15) & (z < 0.10)
    if region.sum() >= 50:
        A = np.stack([x[region], y[region], np.ones(region.sum())], axis=1)
        h = z[region]
        use = np.abs(h - np.median(h)) < 0.04
        for _ in range(4):                      # 바닥이 아닌 점(낮은 물체)은 잔차가 크므로 빼고 다시 맞춘다
            if use.sum() < 30:
                break
            coef = np.linalg.lstsq(A[use], h[use], rcond=None)[0]
            res = h - A @ coef
            use = np.abs(res) < 0.015
        if use.sum() >= 30:
            out['floor'] = {'height_c_m': round(float(coef[2]), 4), 'slope_forward_deg': round(math.degrees(math.atan(coef[0])), 2),
                            'slope_left_deg': round(math.degrees(math.atan(coef[1])), 2), 'inlier_points': int(use.sum()),
                            'region_points': int(region.sum()), 'residual_p95_m': round(float(np.percentile(np.abs(res[use]), 95)), 4)}
    front = (x > 0.2) & (x < 2.0) & (np.abs(y) < 0.6) & (np.hypot(x, y) > 0.19)
    band = front & (z >= 0.025) & (z <= 0.35)
    out['front_points'] = int(front.sum())
    out['front_band_points'] = int(band.sum())
    out['front_band_nearest_x_m'] = None if band.sum() < 5 else round(float(np.percentile(x[band], 2)), 3)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--seconds', type=float, default=15.0)
    ap.add_argument('--sim-time', action='store_true')
    ap.add_argument('--out', help='결과 JSON(이미 있으면 덮지 않음)')
    args = ap.parse_args(argv)
    if args.out and Path(args.out).exists():
        raise SystemExit('이미 있는 파일입니다: %s' % args.out)
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformException, TransformListener

    rclpy.init()
    node = Node('depth_field_check', parameter_overrides=[Parameter('use_sim_time', value=bool(args.sim_time))])
    tf = Buffer()
    TransformListener(tf, node)
    got = {'cloud': [], 'marked': [], 'codes': {}, 'analyses': [], 'costmap_front': [], 'tf_errors': 0, 'frames': set()}
    last = [0.0]

    def on_cloud(m):
        now = time.monotonic()
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        got['cloud'].append((now, node.get_clock().now().nanoseconds * 1e-9 - stamp))
        got['frames'].add(m.header.frame_id)
        if now - last[0] < 0.5:                     # 큰 점군은 1초에 두 번만 분석한다
            return
        try:
            t = tf.lookup_transform('base_footprint', m.header.frame_id, rclpy.time.Time()).transform
        except TransformException:
            got['tf_errors'] += 1
            return
        last[0] = now
        p = point_cloud2.read_points_numpy(m, field_names=('x', 'y', 'z')).reshape(-1, 3)[::7].astype(float)
        p = p[np.isfinite(p).all(axis=1) & (np.linalg.norm(p, axis=1) < 4.0)]
        body = p @ rotation(t.rotation).T + np.array([t.translation.x, t.translation.y, t.translation.z])
        a = analyse(body)
        a['camera_height_m'] = round(t.translation.z, 4)
        got['analyses'].append(a)

    def on_costmap(m):
        try:
            t = tf.lookup_transform(m.header.frame_id, 'base_footprint', rclpy.time.Time()).transform
        except TransformException:
            return
        grid = np.asarray(m.data).reshape(m.info.height, m.info.width)
        jj, ii = np.nonzero(grid == 100)
        world = np.stack([m.info.origin.position.x + (ii + 0.5) * m.info.resolution,
                          m.info.origin.position.y + (jj + 0.5) * m.info.resolution], axis=1)
        yaw = 2 * math.atan2(t.rotation.z, t.rotation.w)
        d = world - [t.translation.x, t.translation.y]
        bx = math.cos(yaw) * d[:, 0] + math.sin(yaw) * d[:, 1]
        by = -math.sin(yaw) * d[:, 0] + math.cos(yaw) * d[:, 1]
        got['costmap_front'].append(int(((bx > 0.3) & (bx < 1.5) & (np.abs(by) < 0.4)).sum()))

    be = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(PointCloud2, '/camera/depth/points', on_cloud, be)
    node.create_subscription(PointCloud2, '/depth_obstacles/points', lambda m: got['marked'].append((time.monotonic(), m.width)), be)

    def on_status(m):
        try:
            code = json.loads(m.data).get('code', '-')
        except ValueError:
            code = 'UNPARSABLE'
        got['codes'][code] = got['codes'].get(code, 0) + 1
    node.create_subscription(String, '/auto_mapping/depth_status', on_status, 10)
    node.create_subscription(OccupancyGrid, '/local_costmap/costmap', on_costmap, QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    start = time.monotonic()
    while time.monotonic() - start < args.seconds + 2.0:
        rclpy.spin_once(node, timeout_sec=0.05)
        if time.monotonic() - start < 2.0:          # 처음 2 s는 TF·연결 준비: 기록에서 뺀다
            for key in ('cloud', 'marked', 'costmap_front', 'analyses'):
                got[key].clear()
            got['codes'].clear()
            got['tf_errors'] = 0

    def hz(rows):
        return round((len(rows) - 1) / (rows[-1][0] - rows[0][0]), 2) if len(rows) > 1 else 0.0

    def med(values):
        values = [v for v in values if v is not None]
        return round(float(np.median(values)), 4) if values else None

    ages = [a for _, a in got['cloud']]
    floors = [a['floor'] for a in got['analyses'] if 'floor' in a]
    result = {
        'seconds': args.seconds, 'sim_time': args.sim_time, 'cloud_frames': sorted(got['frames']),
        'cloud': {'count': len(got['cloud']), 'hz': hz(got['cloud']), 'age_median_s': med(ages),
                  'age_max_s': round(max(ages), 3) if ages else None},
        'filter': {'marked_count': len(got['marked']), 'marked_hz': hz(got['marked']), 'marked_points_median': med([w for _, w in got['marked']]),
                   'status_codes': got['codes']},
        'floor': {k: med([f[k] for f in floors]) for k in ('height_c_m', 'slope_forward_deg', 'slope_left_deg', 'residual_p95_m', 'inlier_points')} if floors else None,
        'front': {k: med([a[k] for a in got['analyses']]) for k in ('front_points', 'front_band_points', 'front_band_nearest_x_m', 'camera_height_m')},
        'local_costmap_front_lethal_cells': {'samples': len(got['costmap_front']), 'median': med(got['costmap_front'])},
        'tf_errors': got['tf_errors']}
    flags = []
    if not got['cloud']:
        result['verdict'] = 'UNCERTAIN: 점군을 받지 못함(연결·QoS·domain 확인)'
    else:
        result['verdict'] = 'MEASURED'
        if result['cloud']['hz'] < 3.0:
            flags.append('CLOUD_HZ_BELOW_3')
        if not got['marked']:
            flags.append('NO_FILTER_OUTPUT')
        if got['codes'] and got['codes'].get('DEPTH_READY', 0) < 0.8 * sum(got['codes'].values()):
            flags.append('FILTER_NOT_READY_OVER_20PCT')
        if result['floor'] is None:
            flags.append('FLOOR_NOT_MEASURED')
        elif abs(result['floor']['height_c_m']) > 0.015 or abs(result['floor']['slope_forward_deg']) > 1.5:
            flags.append('FLOOR_OFFSET_CHECK_CAMERA_TF')
    result['flags'] = flags
    text = json.dumps(result, ensure_ascii=False, indent=1)
    print(text)
    if args.out:
        Path(args.out).write_text(text)
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if got['cloud'] else 2


if __name__ == '__main__':
    sys.exit(main())
