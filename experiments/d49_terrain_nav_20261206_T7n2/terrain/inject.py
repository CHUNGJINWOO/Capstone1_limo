"""[d49 A3/A6] 실차 깊이 장면에 가상의 낮은 물체·전선·턱·경사·낙차를 광선 교차로 합성해 넣는다.

원리: 화소 광선 P(z) = o + z·r (o: 카메라 위치, r: 깊이 1당 base 방향). 축 정렬 상자는 slab 교차로 첫 교차 깊이를 구하고,
측정 깊이보다 가까우면 바꾼다. 실제 센서 잡음은 '그 화소의 측정깊이/바닥 예상깊이' 비를 곱해 옮긴다.
두 가지 가정을 모두 보고한다:
  optimistic  : 새 표면은 항상 깊이가 돌아온다.
  pessimistic : 원래 무효(0)였던 화소는 새 표면에서도 무효(바닥 재질·거리의 결손이 그대로라고 가정).
한계: 합성이다. 가는 전선은 실제 스테레오/구조광에서 상자 근사보다 훨씬 잘 안 찍힌다(정합 창보다 가늘면 사라짐).
여기서 '전선 검출'은 기하 처리의 상한이지 센서 검출 성능이 아니다.
"""
import numpy as np


def box_hit(rays, o, lo, hi):
    with np.errstate(divide='ignore', invalid='ignore'):
        t1 = (np.asarray(lo) - o) / rays
        t2 = (np.asarray(hi) - o) / rays
    near = np.nanmax(np.minimum(t1, t2), axis=-1)
    far = np.nanmin(np.maximum(t1, t2), axis=-1)
    return np.where((far >= near) & (near > 0.05), near, np.inf)


def floor_depth(rays, o, z=0.0):
    rz = rays[..., 2]
    with np.errstate(divide='ignore'):
        t = np.where(rz < -1e-4, (z - o[2]) / np.where(rz < -1e-4, rz, -1), np.inf)
    return np.where(t > 0, t, np.inf)


def scene(kind, D, rays, o):
    """반환 (새 표면의 깊이(교차 없으면 inf), 대체 영역 마스크(바닥 자체가 바뀌는 화소), 관심 x 구간)."""
    nothing = np.zeros(rays.shape[:-1], bool)
    if kind.startswith('box'):
        h = int(kind[3:]) / 100
        return box_hit(rays, o, (D, -0.05, 0.0), (D + 0.10, 0.05, h)), nothing, (D - 0.05, D + 0.15)
    if kind.startswith('cable'):
        d = int(kind[5:]) / 1000
        return box_hit(rays, o, (D, -0.30, 0.0), (D + d, 0.30, d)), nothing, (D - 0.05, D + 0.10)
    if kind == 'sill24':
        return box_hit(rays, o, (D, -0.70, 0.0), (D + 0.03, 0.70, 0.024)), nothing, (D - 0.05, D + 0.10)
    if kind == 'stepup24':
        return box_hit(rays, o, (D, -1.5, 0.0), (D + 4.0, 1.5, 0.024)), nothing, (D - 0.05, D + 0.25)
    if kind == 'ramp7':
        # 길이 0.2 m, 7° 경사 뒤 2.45 cm 높은 평지
        s, L = np.tan(np.radians(7.0)), 0.20
        rx, rz = rays[..., 0], rays[..., 2]
        with np.errstate(divide='ignore', invalid='ignore'):
            t = (s * (o[0] - D) - o[2]) / (rz - s * rx)
        x = o[0] + t * rx
        on = (t > 0) & (x >= D) & (x <= D + L)
        top = floor_depth(rays, o, s * L)
        xt = o[0] + np.where(np.isfinite(top), top, 0) * rx
        hit = np.where(on, t, np.where(np.isfinite(top) & (xt > D + L), top, np.inf))
        return hit, nothing, (D - 0.05, D + 0.30)
    if kind.startswith('drop'):
        depth = int(kind[4:]) / 100
        base = floor_depth(rays, o)
        x = o[0] + np.where(np.isfinite(base), base, 0) * rays[..., 0]
        region = np.isfinite(base) & (x > D)
        return np.where(region, floor_depth(rays, o, -depth), np.inf), region, (D, D + 0.30)
    raise ValueError(kind)


def inject(depth, rays, o, kind, D, mode):
    """depth(m, 0=무효) → 합성 깊이, 바뀐 화소 마스크, 관심 구간."""
    hit, replace, span = scene(kind, D, rays, o)
    ground = floor_depth(rays, o)
    with np.errstate(invalid='ignore', divide='ignore'):
        ratio = np.where((depth > 0) & np.isfinite(ground), depth / ground, 1.0)
    ratio = np.where(np.abs(ratio - 1) < 0.03, ratio, 1.0)
    changed = np.isfinite(hit) & (replace | (depth <= 0) | (hit < depth))
    if mode == 'pessimistic':
        changed &= depth > 0
    out = depth.copy()
    out[changed] = (hit * ratio)[changed]
    return out, changed, span
