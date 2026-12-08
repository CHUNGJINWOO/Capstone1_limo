"""합성 깊이 영상(광선-상자 교차). 시험 전용이며 실제 센서의 잡음·반사·모서리 효과를 대표하지 않는다.

장면: base_footprint 좌표의 축 정렬 상자 목록. kind = 'solid'(보통 면), 'glass'(맞으면 측정 무효), 'mirror'(수평 거울: 광선을 위로
반사해 계속 추적 → 바닥 아래 가상상이 생긴다). 깊이는 optical z [m]이며 아무것도 맞지 않으면 inf.
"""
import numpy as np


def box(x0, x1, y0, y1, z0, z1, kind='solid'):
    return (np.array([x0, y0, z0], float), np.array([x1, y1, z1], float), kind)


def _hit(origin, direction, lo, hi, s_min=1e-6):
    """slab 교차: 광선 origin + s*direction이 상자에 처음 닿는 s(없으면 inf)와 닿은 면의 축."""
    with np.errstate(divide='ignore', invalid='ignore'):
        t1 = (lo - origin) / direction
        t2 = (hi - origin) / direction
    near = np.fmin(t1, t2)
    far = np.fmax(t1, t2)
    parallel = direction == 0
    inside = (origin >= lo) & (origin <= hi)
    near = np.where(parallel, np.where(inside, -np.inf, np.inf), near)
    far = np.where(parallel, np.where(inside, np.inf, -np.inf), far)
    enter = near.max(axis=-1)
    leave = far.min(axis=-1)
    s = np.where((enter <= leave) & (enter > s_min), enter, np.inf)
    return s, near.argmax(axis=-1)


def render(cam, shape, boxes, noise_rel=0.0, seed=0, max_range=8.0):
    """cam(cliff_profile.Camera)에서 본 깊이 영상. noise_rel: 깊이에 비례한 정규 잡음 비율."""
    h, w = shape
    v, u = np.mgrid[0:h, 0:w]
    rays = np.stack(((u - cam.cx) / cam.fx, (v - cam.cy) / cam.fy, np.ones((h, w))), axis=-1)
    d = rays @ np.asarray(cam.rotation, float).T
    origin = np.broadcast_to(np.asarray(cam.translation, float), d.shape)
    best = np.full((h, w), np.inf)
    kind = np.full((h, w), '', dtype=object)
    for lo, hi, k in boxes:
        s, _ = _hit(origin, d, lo, hi)
        closer = s < best
        best[closer] = s[closer]
        kind[closer] = k
    depth = best.copy()
    depth[kind == 'glass'] = np.inf
    mirror = kind == 'mirror'
    if mirror.any():                                       # 윗면에서 수직 성분을 뒤집어 계속 추적
        start = origin + np.where(np.isfinite(best), best, 0)[..., None] * d
        reflected = d * np.array([1.0, 1.0, -1.0])
        again = np.full((h, w), np.inf)
        for lo, hi, k in boxes:
            if k == 'mirror':
                continue
            s, _ = _hit(start, reflected, lo, hi)
            again = np.minimum(again, s)
        depth[mirror] = (best + again)[mirror]
    depth[depth > max_range] = np.inf
    if noise_rel:
        rng = np.random.default_rng(seed)
        depth = depth * (1.0 + rng.normal(0.0, noise_rel, depth.shape))
    return depth
