"""합성 깊이 영상 시험(노트북): 숙인 로봇에서 바닥/단차/장애물이 어떻게 분류되는지 보정 전·후로 비교한다.

학습 메모: 실제 깊이 영상은 녹화에 없어서 기하만 확인한다. 카메라 내부값은 근삿값이고 센서 잡음은 별도로 넣는다.
"""
import math, sys, types
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).parent))
from light_depth.core import Projector, Settings

W, H, FX = 640, 400, 475.0
cam = np.array([0.083, 0.03, 0.192])                     # base_footprint 기준 카메라 위치(TF 근삿값)
T = types.SimpleNamespace(translation=types.SimpleNamespace(x=cam[0], y=cam[1], z=cam[2]),
                          rotation=types.SimpleNamespace(x=-0.5, y=0.5, z=-0.5, w=0.5))
S = Settings(clear_range_step=0.1, clear_height_step=0.025)
P = Projector([FX, 0, W / 2, 0, FX, H / 2, 0, 0, 1], W, H, T, S)
u, v = np.meshgrid(np.arange(W), np.arange(H))
ray = np.stack([np.ones(u.shape), -(u - W / 2) / FX, -(v - H / 2) / FX], -1)   # 몸체 좌표 광선(x 앞, y 왼쪽, z 위)

def scene(pitch_deg, roll_deg, floor_ahead=0.0, box=None, noise=0.0, seed=1):
    """pitch + = 앞숙임. 중력 좌표에서 바닥(높이 floor_ahead)과 상자를 광선 추적한다."""
    p, r = math.radians(pitch_deg), math.radians(roll_deg)
    Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    Rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    R = Ry @ Rx                                             # 몸체 → 중력
    o = R @ cam; d = ray @ R.T
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (floor_ahead - o[2]) / d[..., 2]
        t = np.where((d[..., 2] < 0) & (t > 0), t, np.inf)
        if box:
            bx, half, height = box
            tb = (bx - o[0]) / d[..., 0]
            q = o + tb[..., None] * d
            hit = (tb > 0) & (np.abs(q[..., 1]) < half) & (q[..., 2] <= floor_ahead + height) & (q[..., 2] >= floor_ahead)
            t = np.where(hit & (tb < t), tb, t)
    z = np.where(np.isfinite(t), t, 0.0).astype(np.float32)  # ray 의 x 성분이 1 이므로 t = 광학축 깊이
    if noise:
        z = np.where(z > 0, z * (1 + np.random.default_rng(seed).normal(0, noise, z.shape)), 0).astype(np.float32)
    du = ((R.T @ np.array([0, 0, 1]))[0], (R.T @ np.array([0, 0, 1]))[1])
    return z, du

def count(z, tilt, region=None):
    o, c, _ = P.process(z, tilt)
    if region is not None and len(o):
        o = o[(o[:, 0] > region[0]) & (o[:, 0] < region[1]) & (np.abs(o[:, 1]) < 0.2)]
    return len(o), len(c)

def main():
    print('%-34s %-22s %-22s' % ('장면', '보정 전 (장애물,지우기)', '보정 후'))
    ok = True
    rows = [('평지 수평', scene(0, 0)), ('평지, 앞숙임 5도', scene(5, 0)), ('앞숙임 5.8도 + 좌측 기울기', scene(3, -5)),
            ('단차 걸침(앞 바닥 -1cm), 숙임 5도', scene(5, 0, floor_ahead=-0.01)), ('단차 걸침, 잡음 0.3%', scene(5, 0, floor_ahead=-0.01, noise=0.003))]
    for name, (z, du) in rows:
        a, b = count(z, None), count(z, du)
        print('%-34s %-22s %-22s' % (name, a, b))
        if '잡음' not in name:
            ok &= b[0] == 0
    print()
    for name, pitch in (('5cm 높이 상자 0.8 m, 수평', 0), ('5cm 높이 상자 0.8 m, 앞숙임 5도', 5), ('5cm 높이 상자 0.8 m, 뒤숙임 5도', -5)):
        z, du = scene(pitch, 0, box=(0.8, 0.15, 0.05))
        a, b = count(z, None, (0.7, 0.9)), count(z, du if pitch else None, (0.7, 0.9))
        print('%-34s 상자 위치 장애물점  전 %d  후 %d' % (name, a[0], b[0])); ok &= b[0] > 0
    print()
    for name, kw in (('아래층에서 위층(+2cm)을 수평으로 봄', dict(floor_ahead=0.02)), ('같은 장면, 잡음 0.3%', dict(floor_ahead=0.02, noise=0.003))):
        z, _ = scene(0, 0, **kw); print('%-34s (장애물,지우기) %s  ← 기울기 보정과 무관' % (name, count(z, None)))
    z, du = scene(0, 0); same = all(np.array_equal(x, y) for x, y in zip(P.process(z, None)[:2], P.process(z, None)[:2]))
    print('\n판정:', 'PASS' if ok else 'FAIL', '(기울어진 평지·단차 걸침에서 바닥 장애물 0, 5cm 상자 유지)')


if __name__ == '__main__':
    main()
