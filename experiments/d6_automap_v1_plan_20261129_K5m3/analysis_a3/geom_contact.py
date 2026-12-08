"""[Claude-05 분석, 읽기 전용] STALL 시점의 정답 위치에서 로봇 충돌 형상과 월드 충돌 형상의 거리 계산.

왜: Safety Gate의 STALL 판정(명령·바퀴 속도는 있는데 LiDAR 속도≈0)이 '실제 접촉'인지, 접촉이라면 어떤 물체·높이인지 저장 로그만으로
확인한다. 새 Gazebo 실행 없이 월드 SDF·모델 충돌 메시(OBJ)를 읽어 높이별 단면(평면과 삼각형의 교선)을 만들고, 로봇 충돌 상자·바퀴·
LiDAR·상부 구조의 2D 투영과 최소 거리를 잰다.
좌표: 월드 = 스폰(10.09, -6.98, yaw 0) + 정답(spawn 프레임). 길이 [m], 각 [rad].
한계: 정답 위치는 벽시각 근접 표본(±0.05 s 수준)이고, 물리 엔진의 접촉 여유(수 mm)와 로봇 롤·피치는 반영하지 않는다.
"""
import math
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
WORLD = REPO / 'experiments/office_limo_sim_20261113/office_limo.world'
RMF = Path(os.path.expanduser('~/rmf_demos_humble'))
MODEL_DIRS = [RMF / 'models', RMF / 'ws/install/rmf_demos_assets/share/rmf_demos_assets/models',
              RMF / 'ws/install/rmf_demos_maps/share/rmf_demos_maps/maps/office/models']
SPAWN = (10.09, -6.98)
# 로봇 충돌 부품: (이름, x_min, x_max, y_min, y_max, z_min, z_max) — model.sdf limo_eval_diff 값(모델 원점 z=0.05)
ROBOT = [('base', -0.14, 0.14, -0.065, 0.065, 0.03, 0.13),
         ('wheel_FL', 0.055, 0.145, 0.070, 0.115, 0.005, 0.095), ('wheel_FR', 0.055, 0.145, -0.115, -0.070, 0.005, 0.095),
         ('wheel_RL', -0.145, -0.055, 0.070, 0.115, 0.005, 0.095), ('wheel_RR', -0.145, -0.055, -0.115, -0.070, 0.005, 0.095),
         ('lidar', 0.068, 0.138, -0.035, 0.035, 0.146, 0.186), ('top_tower', 0.0, 0.10, -0.04, 0.04, 0.165, 0.225)]
LIDAR_Z = 0.166


def rot(p, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.stack([c * p[..., 0] - s * p[..., 1], s * p[..., 0] + c * p[..., 1]], axis=-1)


def read_obj(path):
    v, f = [], []
    for line in open(path, errors='replace'):
        t = line.split()
        if not t:
            continue
        if t[0] == 'v':
            v.append([float(x) for x in t[1:4]])
        elif t[0] == 'f':
            idx = [int(x.split('/')[0]) for x in t[1:]]
            idx = [i - 1 if i > 0 else len(v) + i for i in idx]
            f += [(idx[0], idx[k], idx[k + 1]) for k in range(1, len(idx) - 1)]
    return np.array(v), np.array(f)


def find_uri(uri):
    rel = uri.replace('model://', '')
    for d in MODEL_DIRS:
        if (d / rel).exists():
            return d / rel
    return None


def pose6(text):
    return [float(x) for x in (text or '0 0 0 0 0 0').split()]


def box_triangles(sx, sy, sz):
    h = np.array([sx, sy, sz]) / 2
    v = np.array([[a, b, c] for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)]) * h
    quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    f = [(q[0], q[1], q[2]) for q in quads] + [(q[0], q[2], q[3]) for q in quads]
    return v, np.array(f)


def transform(v, pose):
    x, y, z, roll, pitch, yaw = pose
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    r = np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                  [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                  [-sp, cp * sr, cp * cr]])
    return v @ r.T + np.array([x, y, z])


def world_triangles():
    """(이름, 정점, 면) 목록. include 모델의 충돌 형상과 월드 내 inline 모델(문)의 상자 충돌."""
    w = ET.parse(WORLD).getroot().find('world')
    out, missing = [], []
    for inc in w.findall('include'):
        uri, name, p = inc.findtext('uri'), inc.findtext('name') or inc.findtext('uri'), pose6(inc.findtext('pose'))
        d = find_uri(uri)
        if d is None or not (d / 'model.sdf').exists():
            missing.append(uri)
            continue
        m = ET.parse(d / 'model.sdf').getroot().find('.//model')
        mp = pose6(m.findtext('pose'))
        for link in m.findall('link'):
            lp = pose6(link.findtext('pose'))
            for col in link.findall('collision'):
                cp = pose6(col.findtext('pose'))
                g = col.find('geometry')
                if g.find('mesh') is not None:
                    mu = find_uri(g.findtext('mesh/uri'))
                    if mu is None:
                        missing.append(g.findtext('mesh/uri'))
                        continue
                    v, f = read_obj(mu)
                    v = v * np.array([float(x) for x in (g.findtext('mesh/scale') or '1 1 1').split()])
                elif g.find('box') is not None:
                    v, f = box_triangles(*[float(x) for x in g.findtext('box/size').split()])
                else:
                    missing.append('%s:%s' % (name, [c.tag for c in g]))
                    continue
                if 'floor' in (g.findtext('mesh/uri') or ''):
                    continue
                for pp in (cp, lp, mp, p):
                    v = transform(v, pp)
                out.append((name, v, f))
    for m in w.findall('model'):
        p = pose6(m.findtext('pose'))
        for link in m.findall('link'):
            lp = pose6(link.findtext('pose'))
            for col in link.findall('collision'):
                g = col.find('geometry')
                if g.find('box') is None:
                    continue
                v, f = box_triangles(*[float(x) for x in g.findtext('box/size').split()])
                for pp in (pose6(col.findtext('pose')), lp, p):
                    v = transform(v, pp)
                out.append((m.get('name'), v, f))
    return out, missing


def slice_segments(v, f, z):
    """평면 z와 삼각형의 교선(2D 선분 배열 N×2×2)."""
    tri = v[f]
    d = tri[:, :, 2] - z
    hit = (d.min(axis=1) <= 0) & (d.max(axis=1) >= 0)
    segs = []
    for t, dd in zip(tri[hit], d[hit]):
        pts = []
        for i, j in ((0, 1), (1, 2), (2, 0)):
            if (dd[i] <= 0 < dd[j]) or (dd[j] <= 0 < dd[i]):
                a = dd[i] / (dd[i] - dd[j])
                pts.append(t[i, :2] + a * (t[j, :2] - t[i, :2]))
        if len(pts) == 2:
            segs.append(pts)
    return np.array(segs) if segs else np.zeros((0, 2, 2))


def rect_distance(segs, rect):
    """로봇 좌표계 선분들과 축정렬 사각형의 최소 거리(교차·내부면 0)."""
    x0, x1, y0, y1 = rect
    if not len(segs):
        return math.inf, None
    ts = np.linspace(0, 1, 201)[None, :, None]
    pts = segs[:, None, 0, :] + ts * (segs[:, None, 1, :] - segs[:, None, 0, :])
    dx = np.maximum(np.maximum(x0 - pts[..., 0], 0), pts[..., 0] - x1)
    dy = np.maximum(np.maximum(y0 - pts[..., 1], 0), pts[..., 1] - y1)
    dist = np.hypot(dx, dy)
    k = np.unravel_index(np.argmin(dist), dist.shape)
    return float(dist[k]), pts[k]


def contact_report(gx, gy, gyaw, label, radius=1.2):
    wx, wy = SPAWN[0] + gx, SPAWN[1] + gy
    tris, missing = world_triangles()
    near = [(n, v, f) for n, v, f in tris if np.min(np.hypot(v[:, 0] - wx, v[:, 1] - wy)) < radius or
            (v[:, 0].min() - radius < wx < v[:, 0].max() + radius and v[:, 1].min() - radius < wy < v[:, 1].max() + radius)]
    rows = []
    for part, x0, x1, y0, y1, z0, z1 in ROBOT:
        for z in np.linspace(z0 + 0.001, z1 - 0.001, 7):
            for n, v, f in near:
                segs = slice_segments(v, f, z)
                if not len(segs):
                    continue
                local = rot(segs - np.array([wx, wy]), -gyaw)
                keep = np.min(np.hypot(local[..., 0], local[..., 1]), axis=1) < radius
                d, p = rect_distance(local[keep], (x0, x1, y0, y1))
                if d < 0.25:
                    rows.append((d, part, n, float(z), None if p is None else (round(float(p[0]), 3), round(float(p[1]), 3))))
    rows.sort(key=lambda r: r[0])
    seen, best = set(), []
    for r in rows:
        if (r[1], r[2]) not in seen:
            seen.add((r[1], r[2]))
            best.append(r)
    # LiDAR 평면 높이에서의 단면 거리(로봇 중심 기준 방위)와, 바퀴·차체 높이 단면 거리 비교
    lidar = {}
    for n, v, f in near:
        segs = slice_segments(v, f, LIDAR_Z)
        if not len(segs):
            continue
        local = rot(segs - np.array([wx, wy]), -gyaw)
        d, p = rect_distance(local, (0.103, 0.103, 0.0, 0.0))
        if d < 1.0:
            lidar[n] = (round(d, 3), round(math.degrees(math.atan2(p[1], p[0] - 0.103)), 1))
    print(f'== {label}: spawn=({gx:.3f},{gy:.3f},{gyaw:.3f}) world=({wx:.3f},{wy:.3f})  missing_models={len(set(missing))}')
    for d, part, n, z, p in best[:10]:
        print(f'   dist={d * 1000:6.1f} mm  robot={part:9s} obj={n:20s} z={z:.3f}  point_robot={p}')
    print('   LiDAR-plane(z=0.166) distance from sensor [m], bearing[deg]:', dict(sorted(lidar.items(), key=lambda kv: kv[1][0])[:6]))
    return best, lidar


if __name__ == '__main__':
    for arg in sys.argv[1:]:
        label, x, y, th = arg.split(',')
        contact_report(float(x), float(y), float(th), label)
