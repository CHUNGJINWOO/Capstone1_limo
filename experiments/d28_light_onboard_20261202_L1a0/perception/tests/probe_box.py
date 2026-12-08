#!/usr/bin/env python3
"""[Claude-05 12-02] 통합 모의 시험 옆에서 읽기만: 낮은 상자 자리의 costmap 치명 칸·Depth 장애물 점·지우기 광선을 시간순으로 기록.
참값 자세는 모의의 world.csv, costmap 좌표 변환은 TF(base_footprint)를 참값과 맞춰 계산한다. 사용: probe_box.py <run 폴더>"""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener

OUT = Path(sys.argv[1])
BOXES = {'A': (1.9, 1.5, 2.15, 1.75), 'B': (1.2, 2.8, 1.45, 3.05)}
CAM_X = 0.084


def pose():
    try:
        with open(OUT / 'world.csv', 'rb') as f:
            f.seek(0, 2)
            f.seek(max(0, f.tell() - 600))
            rows = [r for r in f.read().decode(errors='replace').split('\n')[:-1] if ',POSE,' in r]
        p = rows[-1].split(',')
        return float(p[2]), float(p[3]), float(p[4])
    except (OSError, IndexError, ValueError):
        return None


def to_world(pts, p):
    c, s = math.cos(p[2]), math.sin(p[2])
    return pts[:, :2] @ np.array([[c, s], [-s, c]]) + p[:2]


def inside(xy, b, m):
    return (xy[:, 0] >= b[0] - m) & (xy[:, 0] <= b[2] + m) & (xy[:, 1] >= b[1] - m) & (xy[:, 1] <= b[3] + m)


def main():
    rclpy.init()
    node = rclpy.create_node('d5_box_probe')
    tf = Buffer()
    TransformListener(tf, node)
    log = open(OUT / 'probe.csv', 'x', buffering=1)
    log.write('t,kind,box,dist,value\n')
    dump = [0.0]
    grids_log = open(OUT / 'gridA.jsonl', 'w', buffering=1)

    def write(kind, name, p, value):
        b = BOXES[name]
        d = math.hypot(max(b[0] - p[0], 0, p[0] - b[2]), max(b[1] - p[1], 0, p[1] - b[3]))
        if d < 1.5:
            log.write('%.3f,%s,%s,%.3f,%d\n' % (time.time(), kind, name, d, value))

    def cloud(m, kind):
        p = pose()
        if p is None:
            return
        raw = point_cloud2.read_points(m, field_names=('x', 'y', 'z'))
        pts = np.column_stack([raw['x'], raw['y'], raw['z']]).astype(float)
        w = to_world(pts, p) if len(pts) else np.empty((0, 2))
        cam = to_world(np.array([[CAM_X, 0.0, 0.0]]), p)[0]
        for name, b in BOXES.items():
            if kind == 'mark':
                write('mark_points', name, p, int(inside(w, b, 0.06).sum()) if len(w) else 0)
            else:  # 지우기 광선(카메라→끝점, 평면) 중 상자 위를 지나는 수
                n = 0
                for end in w:
                    line = cam + (end - cam) * np.linspace(0, 1, 80)[:, None]
                    n += bool(inside(line, b, 0.0).any())
                write('clear_rays_over', name, p, n)

    def grid(m, kind):
        p = pose()
        if p is None:
            return
        try:
            t = tf.lookup_transform(m.header.frame_id, 'base_footprint', rclpy.time.Time()).transform
        except TransformException:
            return
        yaw = 2 * math.atan2(t.rotation.z, t.rotation.w)
        data = np.array(m.data, np.int16).reshape(m.info.height, m.info.width)
        res, ox, oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
        for name, b in BOXES.items():
            xs, ys = np.meshgrid(np.arange(b[0] - 0.05, b[2] + 0.06, 0.025), np.arange(b[1] - 0.05, b[3] + 0.06, 0.025))
            w = np.column_stack([xs.ravel(), ys.ravel()])
            c, s = math.cos(p[2]), math.sin(p[2])
            body = (w - p[:2]) @ np.array([[c, -s], [s, c]])
            c, s = math.cos(yaw), math.sin(yaw)
            g = body @ np.array([[c, s], [-s, c]]) + [t.translation.x, t.translation.y]
            ij = np.floor((g - [ox, oy]) / res).astype(int)
            ok = (ij[:, 0] >= 0) & (ij[:, 0] < m.info.width) & (ij[:, 1] >= 0) & (ij[:, 1] < m.info.height)
            cells = {(i, j) for i, j in ij[ok].tolist() if data[j, i] == 100}
            write(kind, name, p, len(cells))
            if kind == 'local_lethal' and name == 'A' and time.time() - dump[0] >= 0.5:  # 접촉 분석용: 상자 A 주변 치명 칸 중심(세계 좌표)
                dump[0] = time.time()
                lethal = np.argwhere(data == 100)
                cen = np.column_stack([ox + (lethal[:, 1] + 0.5) * res, oy + (lethal[:, 0] + 0.5) * res]) - [t.translation.x, t.translation.y]
                c2, s2 = math.cos(yaw), math.sin(yaw)
                cb = cen @ np.array([[c2, -s2], [s2, c2]])
                c3, s3 = math.cos(p[2]), math.sin(p[2])
                cw = cb @ np.array([[c3, s3], [-s3, c3]]) + p[:2]
                near = cw[(cw[:, 0] > 1.4) & (cw[:, 0] < 2.6) & (cw[:, 1] > 1.0) & (cw[:, 1] < 2.3)]
                grids_log.write(json.dumps({'t': round(time.time(), 2), 'pose': [round(v, 3) for v in p], 'lethal': np.round(near, 3).tolist()}) + '\n')
            if cells:  # 로봇(참값)에서 이 상자의 가장 가까운 치명 칸 중심까지(mm)
                centres = np.array([[ox + (i + 0.5) * res, oy + (j + 0.5) * res] for i, j in cells])
                here = np.array([t.translation.x, t.translation.y])
                write(kind + '_nearest_mm', name, p, int(1000 * np.hypot(*(centres - here).T).min()))

    def plan(m):  # 계획 경로(map)를 참값 좌표로 옮겨 상자 윤곽까지의 최소 거리(mm)
        p = pose()
        if p is None or not m.poses:
            return
        try:
            t = tf.lookup_transform(m.header.frame_id, 'base_footprint', rclpy.time.Time()).transform
        except TransformException:
            return
        yaw = 2 * math.atan2(t.rotation.z, t.rotation.w)
        pts = np.array([[q.pose.position.x, q.pose.position.y] for q in m.poses]) - [t.translation.x, t.translation.y]
        c, s = math.cos(yaw), math.sin(yaw)
        w = to_world(pts @ np.array([[c, -s], [s, c]]), p)
        for name, b in BOXES.items():
            d = np.hypot(np.maximum(np.maximum(b[0] - w[:, 0], 0), w[:, 0] - b[2]), np.maximum(np.maximum(b[1] - w[:, 1], 0), w[:, 1] - b[3]))
            write('plan_gap_mm', name, p, int(1000 * d.min()))

    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(PointCloud2, '/depth_obstacles/points', lambda m: cloud(m, 'mark'), 5)
    node.create_subscription(PointCloud2, '/depth_obstacles/clearing_points', lambda m: cloud(m, 'clear'), 5)
    node.create_subscription(OccupancyGrid, '/local_costmap/costmap', lambda m: grid(m, 'local_lethal'), latched)
    node.create_subscription(OccupancyGrid, '/global_costmap/costmap', lambda m: grid(m, 'global_lethal'), latched)
    node.create_subscription(NavPath, '/plan', plan, 5)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
