"""[Claude-05 12-01] 로봇 외형(로봇 좌표의 축 정렬 직사각형)과 평면 선분들의 거리. ROS를 쓰지 않는다.

[좌표·단위] 참값(gt) 좌표 [m], 자세 yaw [rad]. 로봇 외형은 base_footprint 기준 (x 뒤, x 앞, y 오른쪽, y 왼쪽).
[외형 두 가지]
  sim  : Gazebo 모델(limo_eval_diff)의 충돌 형상 외곽 0.29 × 0.23 m — 모의에서 실제로 부딪히는 크기.
  real : 실차 크기 0.322 × 0.220 m (AgileX 'Limo Pro user manual(EN)' 1.3의 전체 치수 322×220×251 mm, 12-01 확인,
         https://github.com/agilexrobotics/limo_pro_doc ). 앞뒤 기준점 위치(x -0.163…0.159)는 저장소 URDF·메시에서 계산한
         값(x -0.1630…0.1585, 폭 0.2174)을 따랐다. **제조사 문서·저장소 모델의 값이며 우리 실차를 자로 잰 값이 아니다.**
         real 판정은 '실차 크기의 로봇이 같은 궤적을 지났다면'이라는 투영이다. 모의에서 일어난 접촉이 아니다.
"""
import math

import numpy as np

OUTLINES = {'sim': (-0.145, 0.145, -0.115, 0.115),
            'real': (-0.163, 0.159, -0.110, 0.110)}


def corner_radius(outline):
    """base_footprint에서 가장 먼 모서리까지의 거리 [m]."""
    x0, x1, y0, y1 = outline
    return math.hypot(max(abs(x0), abs(x1)), max(abs(y0), abs(y1)))


def to_robot(segments, x, y, yaw):
    """segments (N,4: ax, ay, bx, by)를 로봇 좌표로 옮긴다."""
    c, s = math.cos(yaw), math.sin(yaw)
    d = segments - np.array([x, y, x, y])
    out = np.empty_like(d)
    out[:, 0], out[:, 1] = c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]
    out[:, 2], out[:, 3] = c * d[:, 2] + s * d[:, 3], -s * d[:, 2] + c * d[:, 3]
    return out


def _point_rect(px, py, outline):
    x0, x1, y0, y1 = outline
    return np.hypot(np.maximum(np.maximum(x0 - px, px - x1), 0.0), np.maximum(np.maximum(y0 - py, py - y1), 0.0))


def _crosses(seg, outline):
    """선분이 직사각형과 만나는지(Liang-Barsky)."""
    x0, x1, y0, y1 = outline
    ax, ay = seg[:, 0], seg[:, 1]
    dx, dy = seg[:, 2] - ax, seg[:, 3] - ay
    lo, hi = np.zeros(len(seg)), np.ones(len(seg))
    ok = np.ones(len(seg), bool)
    for p, q in ((-dx, ax - x0), (dx, x1 - ax), (-dy, ay - y0), (dy, y1 - ay)):
        flat = np.abs(p) < 1e-12
        ok &= ~(flat & (q < 0))
        t = np.divide(q, p, out=np.zeros_like(q), where=~flat)
        lo = np.where(~flat & (p < 0), np.maximum(lo, t), lo)
        hi = np.where(~flat & (p > 0), np.minimum(hi, t), hi)
    return ok & (lo <= hi)


def distances(segments, x, y, yaw, outline):
    """자세 하나에서 각 선분과 로봇 외형의 최소 거리 (N,). 겹치면 0."""
    if len(segments) == 0:
        return np.empty(0)
    s = to_robot(np.asarray(segments, float), x, y, yaw)
    ax, ay, bx, by = s[:, 0], s[:, 1], s[:, 2], s[:, 3]
    best = np.minimum(_point_rect(ax, ay, outline), _point_rect(bx, by, outline))
    dx, dy = bx - ax, by - ay
    length2 = dx * dx + dy * dy
    x0, x1, y0, y1 = outline
    for cx, cy in ((x0, y0), (x0, y1), (x1, y0), (x1, y1)):
        t = np.clip(np.divide((cx - ax) * dx + (cy - ay) * dy, length2, out=np.zeros_like(ax), where=length2 > 0), 0.0, 1.0)
        best = np.minimum(best, np.hypot(ax + t * dx - cx, ay + t * dy - cy))
    return np.where(_crosses(s, outline), 0.0, best)


def box_segments(bx, by, half):
    """축 정렬 정사각 상자의 네 변."""
    a, b, c, d = (bx - half, by - half), (bx + half, by - half), (bx + half, by + half), (bx - half, by + half)
    return np.array([[*a, *b], [*b, *c], [*c, *d], [*d, *a]], float)


def box_separation(x, y, yaw, bx, by, half, outline):
    """로봇 외형과 상자의 최소 거리. 로봇 기준점이 상자 안이면 0(변만 보면 완전히 안에 든 경우를 놓친다)."""
    if abs(x - bx) <= half and abs(y - by) <= half:
        return 0.0
    return float(distances(box_segments(bx, by, half), x, y, yaw, outline).min())
