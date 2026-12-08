"""합성 깊이 영상: 높이장 z = f(x, y)(세계 좌표)를 광선 행진으로 렌더링(수직 벽 포함). ROS 없음.

로봇은 원점의 지면에 서 있고 몸체(base)는 그 지점의 지면 법선에 맞춰 기운다(경사로 위 주행 모사).
센서 모형은 단순화한 것이다: 거리 비례 가우시안 잡음, 1 mm 양자화, 무작위·영역 결측. 반사·다중경로·유리·태양광은 없다.
"""
from __future__ import annotations

import math

import numpy as np


def frame_on_terrain(f, eps=0.02):
    """원점 지면에 선 로봇의 (R_world_body, p0). 원점 주변 ±eps 기울기로 법선을 구한다."""
    z = lambda x, y: float(f(np.array([x]), np.array([y]))[0])
    gx = (z(eps, 0) - z(-eps, 0)) / (2 * eps)
    gy = (z(0, eps) - z(0, -eps)) / (2 * eps)
    n = np.array([-gx, -gy, 1.0])
    n /= np.linalg.norm(n)
    xa = np.array([1.0, 0.0, 0.0]) - n[0] * n
    xa /= np.linalg.norm(xa)
    ya = np.cross(n, xa)
    return np.column_stack((xa, ya, n)), np.array([0.0, 0.0, z(0, 0)])


def render(f, cam, s_max=4.0, step=0.004, noise=0.003, dropout=0.02, invalid_region=None, seed=0):
    """cam: 참 카메라(base 기준). 반환 (깊이[m] H×W, 중력 up(base), (R, p0))."""
    r_wb, p0 = frame_on_terrain(f)
    dirs = cam.rays(1).reshape(-1, 3) @ r_wb.T
    org = r_wb @ cam.translation + p0
    n = len(dirs)
    hit = np.full(n, np.nan)
    active = np.arange(n)
    prev = 0.10
    s = prev + step
    while s <= s_max and len(active):
        d = dirs[active]
        below = org[2] + s * d[:, 2] <= f(org[0] + s * d[:, 0], org[1] + s * d[:, 1])
        if below.any():
            idx = active[below]
            lo = np.full(len(idx), prev)
            hi = np.full(len(idx), s)
            di = dirs[idx]
            for _ in range(7):
                mid = 0.5 * (lo + hi)
                b = org[2] + mid * di[:, 2] <= f(org[0] + mid * di[:, 0], org[1] + mid * di[:, 1])
                hi = np.where(b, mid, hi)
                lo = np.where(b, lo, mid)
            hit[idx] = hi
            active = active[~below]
        prev, s = s, s + step
    rng = np.random.default_rng(seed)
    if invalid_region is not None:
        pts = org + np.where(np.isfinite(hit), hit, 0)[:, None] * dirs
        hit[invalid_region(pts[:, 0], pts[:, 1]) & np.isfinite(hit)] = np.nan
    hit = hit * (1 + noise * rng.standard_normal(n))
    hit = np.round(hit * 1000) / 1000
    hit[rng.random(n) < dropout] = np.nan
    up_b = r_wb.T @ np.array([0.0, 0.0, 1.0])
    return hit.reshape(cam.height, cam.width), up_b, (r_wb, p0)


# ---------------------------------------------------------------- 장면
def T(a):
    return math.tan(math.radians(a))


def flat(x, y):
    return np.zeros_like(x)


def scenes():
    """이름 → dict(f=지형, safe=위험 요소를 뺀 연속 지면, kind=기대 형상, slope=(진행, 횡)[deg] 또는 None)."""
    S = {}

    def add(name, f, safe=None, kind='NONE', slope=None, **kw):
        S[name] = dict(f=f, safe=safe or f, kind=kind, slope=slope, **kw)

    add('flat', flat, slope=(0, 0))
    for a in (5, 10, 15):
        add('ramp_up_%d' % a, lambda x, y, a=a: T(a) * np.maximum(0, x - 0.7), slope=(a, 0), slope_from=0.7)
    for a in (5, 10):
        add('ramp_down_%d' % a, lambda x, y, a=a: -T(a) * np.maximum(0, x - 0.7), slope=(-a, 0), slope_from=0.7)
    for a in (5, 10):
        add('cross_ahead_%d' % a, lambda x, y, a=a: T(a) * y * np.clip((x - 0.4) / 0.4, 0, 1), slope=(0, a), slope_from=0.8)
    add('on_ramp_up_10', lambda x, y: T(10) * x, slope=(10, 0))
    add('on_cross_8', lambda x, y: T(8) * y, slope=(0, 8))
    add('on_ramp_up10_to_flat', lambda x, y: T(10) * np.minimum(x, 0.9), slope=(0, 0), slope_from=0.9)
    for r, t in ((0.05, 0.30), (0.10, 0.30), (0.15, 0.28)):
        tag = '%02d_%02d' % (round(r * 100), round(t * 100))
        add('stairs_up_' + tag, lambda x, y, r=r, t=t: r * np.clip(np.floor((x - 0.8) / t) + 1, 0, 4), safe=flat, kind='STAIRS_UP', edge=0.8)
        add('stairs_down_' + tag, lambda x, y, r=r, t=t: -r * np.clip(np.floor((x - 0.7) / t) + 1, 0, 4), safe=flat, kind='STAIRS_DOWN', edge=0.7)
    add('stairs_down_04_40', lambda x, y: -0.04 * np.clip(np.floor((x - 0.6) / 0.40) + 1, 0, 3), safe=flat, kind='STAIRS_DOWN', edge=0.6)
    add('drop_30', lambda x, y: np.where(x > 0.8, -0.30, 0.0), safe=flat, kind='DROP', edge=0.8)
    add('drop_06', lambda x, y: np.where(x > 0.8, -0.06, 0.0), safe=flat, kind='DROP', edge=0.8)
    add('drop_near_50cm', lambda x, y: np.where(x > 0.50, -0.30, 0.0), safe=flat, kind='DROP', edge=0.5)
    add('hole', lambda x, y: np.where((x > 0.8) & (x < 1.05) & (np.abs(y) < 0.15), -0.20, 0.0), safe=flat, kind='DROP', edge=0.8)
    add('hole_small', lambda x, y: np.where((x > 0.9) & (x < 1.0) & (np.abs(y) < 0.08), -0.15, 0.0), safe=flat, kind='DROP', edge=0.9)
    for h in (0.02, 0.03, 0.05, 0.10):
        add('box_%02d' % round(h * 100), lambda x, y, h=h: np.where((x > 0.8) & (x < 0.9) & (np.abs(y) < 0.10), h, 0.0),
            safe=flat, kind='RAISED', edge=0.8)
    add('drop_on_ramp_up10', lambda x, y: T(10) * x - np.where(x > 0.9, 0.20, 0.0), safe=lambda x, y: T(10) * x, kind='DROP', edge=0.9)
    add('missing_patch', flat, safe=flat, slope=(0, 0), invalid_region=lambda x, y: (x > 0.8) & (x < 1.2) & (np.abs(y) < 0.2))
    add('noise_1pct', flat, slope=(0, 0), noise=0.01, dropout=0.10)
    add('noise_2pct', flat, slope=(0, 0), noise=0.02, dropout=0.20)
    return S
