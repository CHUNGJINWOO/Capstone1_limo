#!/usr/bin/env python3
"""[Claude-05 12-02] 실차 Depth 기록으로 기존 방식(전체 점군+filtering.filter_points)과 경량 방식(light_depth.core)을 비교한다.
오프라인·노트북 CPU. 장착 TF는 12-01 현장 후보(base z 0.16, camera z 0.032, pitch 0.044, roll 0.002; 최종 확정 아님).
depthimage_to_laserscan은 **패키지를 실행하지 않고** 같은 원리(가운데 행 띠의 열별 최소 거리)를 흉내 낸 것이다.
사용: python3 -s -B tests/offline_compare.py <bag 폴더> [...]  (ROS 환경 source 필요)"""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
import rosbag2_py
from geometry_msgs.msg import Transform
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from light_depth.core import Projector, Settings, depth_to_metres  # noqa: E402
from light_depth.filtering import filter_points, rotation  # noqa: E402

EVERY, CELL, REF_MIN = 6, 0.05, 5


def mat(t, q):
    m = np.eye(4)
    m[:3, :3] = rotation(type('Q', (), dict(zip('xyzw', q)))())
    m[:3, 3] = t
    return m


def rpy_q(r, p, y=0.0):
    cr, sr, cp, sp, cy, sy = [f(a / 2) for a in (r, p, y) for f in (math.cos, math.sin)]
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def quat(m):
    w = math.sqrt(max(0, 1 + m[0, 0] + m[1, 1] + m[2, 2])) / 2
    if w > 1e-3:
        return ((m[2, 1] - m[1, 2]) / (4 * w), (m[0, 2] - m[2, 0]) / (4 * w), (m[1, 0] - m[0, 1]) / (4 * w), w)
    i = int(np.argmax(np.diag(m[:3, :3])))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1 + m[i, i] - m[j, j] - m[k, k]) * 2
    q = [0.0] * 3
    q[i], q[j], q[k] = s / 4, (m[j, i] + m[i, j]) / s, (m[k, i] + m[i, k]) / s
    return (*q, (m[k, j] - m[j, k]) / s)


def read(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    info, tfs, frames, n = None, {}, [], 0
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic == '/camera/depth/camera_info' and info is None:
            info = deserialize_message(data, CameraInfo)
        elif topic in ('/tf', '/tf_static'):
            for x in deserialize_message(data, TFMessage).transforms:
                p, q = x.transform.translation, x.transform.rotation
                tfs[(x.header.frame_id, x.child_frame_id)] = ((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
        elif topic == '/camera/depth/image_raw':
            if n % EVERY == 0:
                frames.append(deserialize_message(data, Image))
            n += 1
    return info, tfs, frames


def mount(tfs):
    m = mat((0, 0, 0.16), (0, 0, 0, 1)) @ mat((0.084, 0, 0.032), rpy_q(0.002, 0.044))
    m = m @ mat(*tfs[('camera_link', 'camera_color_frame')]) @ mat(*tfs[('camera_color_frame', 'camera_color_optical_frame')])
    tr = Transform()
    tr.translation.x, tr.translation.y, tr.translation.z = (float(v) for v in m[:3, 3])
    tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w = (float(v) for v in quat(m))
    return tr, m


def cells(xy, minimum=1):
    if not len(xy):
        return {}
    c, n = np.unique(np.floor(xy[:, :2] / CELL).astype(int), axis=0, return_counts=True)
    return {tuple(a): int(b) for a, b in zip(c.tolist(), n) if b >= minimum}


def near(cell, table):
    return any((cell[0] + i, cell[1] + j) in table for i in (-1, 0, 1) for j in (-1, 0, 1))


def run(bag):
    info, tfs, frames = read(bag)
    tr, m = mount(tfs)
    k = info.k
    u, v = np.meshgrid(np.arange(info.width), np.arange(info.height))
    rays = np.stack([(u - k[2]) / k[0], (v - k[5]) / k[4], np.ones(u.shape)], -1).astype(np.float32)
    variants = {('stride%d_min%d' % (s, n)): Settings(stride=s, min_points=n) for s in (1, 2, 4) for n in (1, 3)}
    variants['CONTROL_min_height0.15'] = Settings(stride=2, min_points=3, min_height=0.15)
    projectors = {name: Projector(k, info.width, info.height, tr, s) for name, s in variants.items()}
    stats = {name: dict(ref=0, hit=0, low=0, low_hit=0, out=0, extra=0, ms=[], points=[], clear=[]) for name in variants}
    scans = {'d2l_rows1': 1, 'd2l_rows70': 70, 'd2l_rows160': 160}
    scan_stats = {name: dict(ref=0, hit=0, low=0, low_hit=0, out=0, extra=0) for name in scans}
    ref_ms, ref_bytes, floor_h = [], [], []
    for msg in frames:
        depth = depth_to_metres(msg.data, msg.width, msg.height, msg.step, msg.encoding, bool(msg.is_bigendian))
        cloud = point_cloud2.create_cloud_xyz32(Header(frame_id=msg.header.frame_id), (rays * depth[..., None]).reshape(-1, 3))
        t0 = time.thread_time()
        raw = point_cloud2.read_points(cloud, field_names=('x', 'y', 'z'), skip_nans=False)
        pts = np.column_stack([raw[n].ravel() for n in ('x', 'y', 'z')])
        marked, clear, _ = filter_points(pts, tr, 0.20, 2.50, 0.025, 0.35, 0.19)
        a = point_cloud2.create_cloud_xyz32(cloud.header, marked)
        b = point_cloud2.create_cloud_xyz32(cloud.header, clear)
        ref_ms.append((time.thread_time() - t0) * 1000)
        ref_bytes.append(len(a.data) + len(b.data))
        body = marked @ m[:3, :3].T + m[:3, 3]
        ref = cells(body, REF_MIN)
        top = {}
        for c, z in zip(map(tuple, np.floor(body[:, :2] / CELL).astype(int).tolist()), body[:, 2]):
            top[c] = max(top.get(c, 0), float(z))
        low = [c for c in ref if top[c] < 0.12]
        every = cells(body)
        allpts = clear @ m[:3, :3].T + m[:3, 3]
        h = allpts[(np.abs(allpts[:, 2]) < 0.05) & (allpts[:, 0] < 1.5), 2]
        if len(h) > 500:
            floor_h.append(float(np.median(h)))

        def score(st, got):
            st['ref'] += len(ref)
            st['hit'] += sum(near(c, got) for c in ref)
            st['low'] += len(low)
            st['low_hit'] += sum(near(c, got) for c in low)
            st['out'] += len(got)
            st['extra'] += sum(not near(c, every) for c in got)
        for name, pr in projectors.items():
            t0 = time.thread_time()
            d = depth_to_metres(msg.data, msg.width, msg.height, msg.step, msg.encoding, bool(msg.is_bigendian))
            obs, clr, _ = pr.process(d)
            c1 = point_cloud2.create_cloud_xyz32(cloud.header, obs)
            c2 = point_cloud2.create_cloud_xyz32(cloud.header, clr)
            stats[name]['ms'].append((time.thread_time() - t0) * 1000)
            stats[name]['points'].append(len(c1.data) + len(c2.data))
            stats[name]['clear'].append(len(clr))
            score(stats[name], cells(obs))
        for name, rows in scans.items():
            top_row = max(0, int(round(k[5] - rows / 2)))
            band = np.where(depth[top_row:top_row + rows] > 0, depth[top_row:top_row + rows], np.inf)
            norm = np.linalg.norm(rays[top_row:top_row + rows], axis=2)
            dist = np.where((band * norm >= 0.20) & (band * norm <= 2.5), band, np.inf)
            best = np.argmin(dist, axis=0)
            col = np.arange(info.width)
            z = dist[best, col]
            ok = np.isfinite(z)
            p = rays[top_row + best[ok], col[ok]] * z[ok, None]
            score(scan_stats[name], cells(p @ m[:3, :3].T + m[:3, 3]))

    def pct(a, b):
        return round(100 * a / b, 1) if b else None

    def table(st):
        out = {'ref_cells': st['ref'], 'covered_%': pct(st['hit'], st['ref']), 'low_cells': st['low'],
               'low_covered_%': pct(st['low_hit'], st['low']), 'extra_cells_%': pct(st['extra'], st['out'])}
        if 'ms' in st:
            out.update(cpu_ms_median=round(float(np.median(st['ms'])), 2), cpu_ms_p95=round(float(np.percentile(st['ms'], 95)), 2),
                       out_bytes_mean=int(np.mean(st['points'])), clear_points_mean=int(np.mean(st['clear'])))
        return out
    # 장착 기하: 화면 아래 끝 광선이 바닥·높이 8 cm에 닿는 거리(base 중심에서 앞 방향)
    ray = m[:3, :3] @ np.array([0.0, (info.height - 1 - k[5]) / k[4], 1.0])
    visible = {'floor_from_x_m': round(float(m[0, 3] + ray[0] * m[2, 3] / -ray[2]), 3),
               'top_of_8cm_from_x_m': round(float(m[0, 3] + ray[0] * (m[2, 3] - 0.08) / -ray[2]), 3),
               'camera_height_m': round(float(m[2, 3]), 3)}
    return {'bag': str(bag.parent.parent.name), 'frames': len(frames), 'floor_height_median_m': round(float(np.median(floor_h)), 4) if floor_h else None,
            'reference': {'cpu_ms_median': round(float(np.median(ref_ms)), 2), 'out_bytes_mean': int(np.mean(ref_bytes))},
            'light': {n: table(s) for n, s in stats.items()}, 'scan_emulation': {n: table(s) for n, s in scan_stats.items()},
            'visibility': visible}


if __name__ == '__main__':
    print(json.dumps([run(Path(a)) for a in sys.argv[1:]], indent=1))
