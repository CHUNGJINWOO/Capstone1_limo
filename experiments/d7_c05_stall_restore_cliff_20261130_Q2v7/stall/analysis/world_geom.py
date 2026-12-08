"""월드·로봇 SDF 충돌 형상의 평면 거리 계산(읽기만, ROS 없음). contact_z1.py에서 분리한 공용 함수.

원리: 상자·원기둥·구를 '평면 볼록 다각형 + 높이 범위'로 바꾸고, 높이 범위가 겹치는 쌍의 평면 최소 거리를 잰다.
단위 m, rad. 좌표는 월드. 한계: 물리 접촉 여유(수 mm), 로봇 롤·피치, mesh 충돌 형상(이 월드에는 없음)은 반영하지 않는다.
"""
import math
import xml.etree.ElementTree as ET
from pathlib import Path

def pose6(text):
    v = [float(x) for x in (text or '').split()]
    return v + [0.0] * (6 - len(v))


def compose(a, b):
    """a ∘ b (평면 회전 yaw만 부모에 적용, z는 더한다). b의 roll/pitch는 형상 방향에만 쓴다."""
    c, s = math.cos(a[5]), math.sin(a[5])
    return [a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2], b[3], b[4], a[5] + b[5]]


def shape(pose, geom):
    """(다각형 [(x,y)...], z_min, z_max). 지원: box, 수직·수평 cylinder, sphere."""
    x, y, z, roll, pitch, yaw = pose

    def rect(hx, hy):
        c, s = math.cos(yaw), math.sin(yaw)
        return [(x + c * dx - s * dy, y + s * dx + c * dy) for dx, dy in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))]

    def circle(r, n=24):
        return [(x + r * math.cos(2 * math.pi * k / n), y + r * math.sin(2 * math.pi * k / n)) for k in range(n)]

    if geom.find('box') is not None:
        sx, sy, sz = (float(v) for v in geom.findtext('box/size').split())
        return rect(sx / 2, sy / 2), z - sz / 2, z + sz / 2
    if geom.find('cylinder') is not None:
        r, h = float(geom.findtext('cylinder/radius')), float(geom.findtext('cylinder/length'))
        if abs(abs(pitch) - math.pi / 2) < 0.01:                 # 축이 x 방향(수평)
            return rect(h / 2, r), z - r, z + r
        if abs(abs(roll) - math.pi / 2) < 0.01:                  # 축이 y 방향(수평)
            return rect(r, h / 2), z - r, z + r
        return circle(r), z - h / 2, z + h / 2
    if geom.find('sphere') is not None:
        r = float(geom.findtext('sphere/radius'))
        return circle(r), z - r, z + r
    return None


def model_shapes(root_pose, model, prefix):
    out = []
    mp = compose(root_pose, pose6(model.findtext('pose'))) if model.find('pose') is not None else root_pose
    for link in model.findall('link'):
        lp = compose(mp, pose6(link.findtext('pose')))
        for col in link.findall('collision'):
            s = shape(compose(lp, pose6(col.findtext('pose'))), col.find('geometry'))
            if s:
                out.append((prefix + '/' + col.get('name'),) + s)
    return out


def world_shapes(pkg: Path, world: str = 'lounge_evaluation_world.sdf'):
    """월드의 정적 충돌 형상 [(이름, 다각형, z_min, z_max)]. pkg는 limo_capstone 소스 패키지 폴더."""
    w = ET.parse(pkg / 'worlds' / world).getroot().find('world')
    zero = [0.0] * 6
    out, count = [], {}
    for model in w.findall('model'):
        out += model_shapes(zero, model, model.get('name'))
    for inc in w.findall('include'):
        uri = inc.findtext('uri').replace('model://', '')
        count[uri] = count.get(uri, 0) + 1
        m = ET.parse(pkg / 'models' / uri / 'model.sdf').getroot().find('model')
        p = pose6(inc.findtext('pose'))
        out += model_shapes(p, m, '%s#%d@(%.2f,%.2f)' % (uri, count[uri], p[0], p[1]))
    return out


def seg_dist(p, a, b):
    ax, ay, bx, by = a[0], a[1], b[0], b[1]
    dx, dy = bx - ax, by - ay
    t = 0.0 if dx == dy == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


def overlap(P, Q):
    for poly in (P, Q):
        for i in range(len(poly)):
            ex, ey = poly[(i + 1) % len(poly)][0] - poly[i][0], poly[(i + 1) % len(poly)][1] - poly[i][1]
            nx, ny = -ey, ex
            a = [nx * x + ny * y for x, y in P]
            b = [nx * x + ny * y for x, y in Q]
            if max(a) < min(b) or max(b) < min(a):
                return False
    return True


def distance(P, Q):
    if overlap(P, Q):
        return 0.0
    return min(min(seg_dist(p, Q[i], Q[(i + 1) % len(Q)]) for p in P for i in range(len(Q))),
               min(seg_dist(q, P[i], P[(i + 1) % len(P)]) for q in Q for i in range(len(P))))
