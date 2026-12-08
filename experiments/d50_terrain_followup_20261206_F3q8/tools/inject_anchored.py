"""[d50] 합성 물체를 '그 장면에서 실제로 측정된 바닥' 위에 놓는다(d49 inject.py 의 결함 보정. d49 파일은 고치지 않는다).

결함: d49 의 합성은 base_footprint 의 이론상 바닥 z=0 에 물체를 놓았다. 장면에서 측정된 바닥은 TF·기울기 기준 오차로
  -13 ~ +16 mm 어긋난다(west2 +2~8, manual9 -13~-7, manual4 정지 A +15 mm). 바닥이 낮게 보이면 합성 물체는 실제보다
  높아지고(검출 과대), 높게 보이면 바닥에 묻힌다(검출 과소). 5~20 mm 대상에는 치명적이다.
보정: 장면마다 가까운 바닥에 평면 z = a·x + b·y + c 를 맞추고(near_plane), 그 평면이 z=0 이 되는 좌표에서 광선 교차를
  계산한다. 화소의 깊이(광선 매개변수)는 강체 변환에 불변이므로 합성 결과를 원래 화소에 그대로 쓸 수 있다.
  p' = R (p - [0,0,c]),  R: 평면 법선 (-a,-b,1) 을 z 축으로 보내는 회전.
한계: 평면 맞춤이 실패하면 합성하지 않는다(그 장면은 '주입 불가'). 맞춤 영역에 경사면이 섞이면 기준이 그 면을 따른다.
"""
import numpy as np

import data as D
import inject as J

_original = J.inject
_cache = {}
stats = {'fitted': 0, 'failed': 0}


def plane(depth, rays, o):
    key = (hash(depth[::7, ::7].tobytes()), float(o[2]))
    if key not in _cache:
        ok = (depth > 0.2) & (depth < 2.0)
        got = D.near_plane((rays[ok] * depth[ok, None] + o)[::4])
        _cache[key] = None if got is None else got[0]
        stats['failed' if got is None else 'fitted'] += 1
    return _cache[key]


def inject(depth, rays, o, kind, dist, mode):
    got = plane(depth, rays, o)
    if got is None:
        return depth.copy(), np.zeros(depth.shape, bool), (dist, dist)
    a, b, c = got
    R = D.rotation_between(np.array([-a, -b, 1.0]), np.array([0.0, 0.0, 1.0]))
    return _original(depth, rays @ R.T, R @ (np.asarray(o, float) - np.array([0.0, 0.0, c])), kind, dist, mode)
