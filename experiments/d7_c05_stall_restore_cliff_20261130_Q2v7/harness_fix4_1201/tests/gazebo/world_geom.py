"""[Claude-05 12-01] Gazebo 월드의 **충돌 형상**(벽·가구·문)을 참값 좌표의 삼각형으로 읽고, 참값 궤적의 접촉을 판정한다(읽기만).

[왜] 지난 접촉 판정은 시험이 놓은 상자만 보았다. 벽·가구와 닿았는지는 확인한 적이 없다.
[입력] office_limo.world와 include 모델의 model.sdf 충돌 형상(box, cylinder, OBJ mesh). 모의 실행의 resource path 순서로 찾는다.
[좌표] 참값(gt) = 월드 − 시작 기준점(edge.log의 'Locked initial GT world origin') [m, rad].
[높이] 외형마다 부품의 (직사각형, z 아래, z 위)가 있고, 그 높이에 걸치는 삼각형 조각만 평면에 투영해 선분으로 만든다.
[한계] ① 정지(static)가 아닌 모델·로봇 모델은 제외한다(목록을 남긴다). 문은 월드 파일의 닫힌 자리로 둔다.
       ② 닫힌 물체의 **안쪽**에 로봇 전체가 들어간 경우는 따로 찾지 않는다(들어가려면 면을 먼저 지나므로 궤적에서 잡힌다).
       ③ 상자(시험이 놓은 장애물)는 여기 없다 — contact_judge가 본다. ④ 표본 사이의 참값은 모른다(UNCERTAIN_GAP).
"""
import hashlib
import math
import os
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

import contact_judge as J
from geom2d import OUTLINES, corner_radius, distances

# 외형별 부품: (이름, (x0, x1, y0, y1), z0, z1). sim은 model.sdf의 충돌 형상(바닥에서의 높이), real은 전체를 한 부품으로(보수적).
PARTS = {'sim': [('body', OUTLINES['sim'], 0.005, 0.125), ('upper', (0.0, 0.138, -0.04, 0.04), 0.125, 0.22)],
         'real': [('body', OUTLINES['real'], 0.005, 0.251)]}     # 높이 251 mm = 제조사 문서
WATCH_M = 0.25          # 이보다 먼 물체는 거리를 계산하지 않는다
CELL_M = 0.5


def model_dirs(repo, home=None):
    rmf = Path(home or os.path.expanduser('~/rmf_demos_humble'))
    return [Path(repo) / 'capstone_ws/src/limo_capstone/models', rmf / 'models',
            rmf / 'ws/install/rmf_demos_assets/share/rmf_demos_assets/models',
            rmf / 'ws/install/rmf_demos_maps/share/rmf_demos_maps/maps/office/models']


DEFAULT_WORLD = 'experiments/office_limo_sim_20261113/office_limo.world'


def run_world_path(run, repo):
    """그 run이 쓴 월드 파일. env.txt의 'gz_world=<경로> gz_world_sha256=<해시>' 줄이 없으면 기본 월드(지난 시험 실행기는
    GZ_WORLD를 넘기지 않았다). 줄이 있으면 파일이 있고 해시가 같아야 한다 — 아니면 다른 월드로 판정하지 않고 ValueError."""
    try:
        text = (Path(run) / 'env.txt').read_text(errors='replace')
    except OSError:
        text = ''
    found = set(re.findall(r'^gz_world=(\S+) gz_world_sha256=([0-9a-f]{64})$', text, re.M))
    if not found:
        if re.search(r'^gz_world=', text, re.M):
            raise ValueError('WORLD_RECORD_BROKEN: %s' % run)
        return Path(repo) / DEFAULT_WORLD
    if len(found) != 1:
        raise ValueError('WORLD_RECORD_CONFLICT: %s' % run)
    path, want = found.pop()
    if not Path(path).is_file() or hashlib.sha256(Path(path).read_bytes()).hexdigest() != want:
        raise ValueError('WORLD_FILE_CHANGED_OR_MISSING: %s' % path)
    return Path(path)


class Worlds:
    """run마다 그 run의 월드를 읽어 둔다. (월드, 단면 캐시)를 돌려준다."""

    def __init__(self, repo, home=None):
        self.repo, self.home, self._loaded = repo, home, {}

    def for_run(self, run):
        path = run_world_path(run, self.repo)
        if path not in self._loaded:
            self._loaded[path] = (load_world(path, self.repo, self.home), {})
        return self._loaded[path]


def pose_matrix(text):
    x, y, z, r, p, w = [float(v) for v in (text or '0 0 0 0 0 0').split()]
    cr, sr, cp, sp, cw, sw = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(w), math.sin(w)
    m = np.eye(4)
    m[:3, :3] = [[cw * cp, cw * sp * sr - sw * cr, cw * sp * cr + sw * sr],
                 [sw * cp, sw * sp * sr + cw * cr, sw * sp * cr - cw * sr],
                 [-sp, cp * sr, cp * cr]]
    m[:3, 3] = [x, y, z]
    return m


def read_obj(path):
    v, tri = [], []
    for line in Path(path).read_text(errors='replace').splitlines():
        f = line.split()
        if not f:
            continue
        if f[0] == 'v':
            v.append([float(a) for a in f[1:4]])
        elif f[0] == 'f':
            idx = [int(a.split('/')[0]) for a in f[1:]]
            idx = [i - 1 if i > 0 else len(v) + i for i in idx]
            tri += [(idx[0], idx[k], idx[k + 1]) for k in range(1, len(idx) - 1)]
    if not tri:
        raise ValueError('OBJ에 면이 없다: %s' % path)
    return np.array(v)[np.array(tri)]


def box_tris(size):
    hx, hy, hz = [s / 2 for s in size]
    c = np.array([[sx * hx, sy * hy, sz * hz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    # 꼭짓점 번호 = 4·(x 양) + 2·(y 양) + (z 양). 면마다 둘레 순서 4점 → 삼각형 2개.
    quads = [(0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4), (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5)]
    return np.array([c[[a, b, d]] for a, b, d, _ in quads] + [c[[a, d, e]] for a, _, d, e in quads])


def cylinder_tris(radius, length, n=24):
    a = np.linspace(0, 2 * math.pi, n, endpoint=False)
    out = []
    for i in range(n):
        j = (i + 1) % n
        p, q = (radius * math.cos(a[i]), radius * math.sin(a[i])), (radius * math.cos(a[j]), radius * math.sin(a[j]))
        lo, hi = -length / 2, length / 2
        out += [[(*p, lo), (*q, lo), (*q, hi)], [(*p, lo), (*q, hi), (*p, hi)]]
    return np.array(out)


def _transform(tris, m):
    return tris @ m[:3, :3].T + m[:3, 3]


def _model_triangles(model, base, dirs, meshes):
    out = []
    for link in model.findall('link'):
        lm = base @ pose_matrix(link.findtext('pose'))
        for col in link.findall('collision'):
            cm = lm @ pose_matrix(col.findtext('pose'))
            g = col.find('geometry')[0]
            if g.tag == 'box':
                t = box_tris([float(v) for v in g.findtext('size').split()])
            elif g.tag == 'cylinder':
                t = cylinder_tris(float(g.findtext('radius')), float(g.findtext('length')))
            elif g.tag == 'mesh':
                uri = g.findtext('uri')
                rel = re.sub(r'^(model|file)://', '', uri)
                found = next((d / rel for d in dirs if (d / rel).is_file()), None)
                if found is None or found.suffix.lower() != '.obj':
                    raise ValueError('읽을 수 없는 mesh: %s' % uri)
                meshes[str(found)] = hashlib.sha256(found.read_bytes()).hexdigest()
                t = read_obj(found) * np.array([float(v) for v in (g.findtext('scale') or '1 1 1').split()])
            elif g.tag == 'plane':
                continue
            else:
                raise ValueError('지원하지 않는 형상: %s' % g.tag)
            out.append(_transform(t, cm))
    return out


def load_world(world, repo, home=None):
    """{'objects': {이름: (N,3,3) 월드 좌표 삼각형}, 'excluded': [...], 'meshes': {경로: sha256}, 'world_sha256': ...}"""
    # 모의 실행처럼 월드 파일 옆의 모델(시험용 사본)도 찾는다. 같은 이름이면 기존 순서가 먼저다.
    dirs = model_dirs(repo, home) + [Path(world).resolve().parent]
    data = Path(world).read_bytes()
    w = ET.fromstring(data).find('world')
    objects, excluded, meshes = {}, [], {}
    for m in w.findall('model'):                                  # 월드에 직접 적힌 모델(문, 바닥)
        t = _model_triangles(m, pose_matrix(m.findtext('pose')), dirs, meshes)
        if t:
            objects[m.get('name')] = np.concatenate(t)
    for inc in w.findall('include'):
        name, uri = inc.findtext('name'), inc.findtext('uri')
        folder = re.sub(r'^model://', '', uri)
        sdf = next((d / folder / 'model.sdf' for d in dirs if (d / folder / 'model.sdf').is_file()), None)
        if (inc.findtext('static') or '').strip().lower() not in ('true', '1') and folder != 'building_L1':
            excluded.append('%s(정지 아님)' % name)
            continue
        if sdf is None:
            raise ValueError('모델을 찾을 수 없다: %s' % uri)
        model = ET.parse(sdf).getroot().find('model')
        t = _model_triangles(model, pose_matrix(inc.findtext('pose') or model.findtext('pose')), dirs, meshes)
        if t:
            objects[name] = np.concatenate(t)
        else:
            excluded.append('%s(충돌 형상 없음)' % name)
    return {'objects': objects, 'excluded': excluded, 'meshes': meshes, 'world_sha256': hashlib.sha256(data).hexdigest()}


def clip_z(tri, z0, z1):
    """삼각형에서 z0 ≤ z ≤ z1인 조각의 꼭짓점 목록(없으면 [])."""
    poly = [tuple(p) for p in tri]
    for limit, keep in ((z0, lambda z, lim: z >= lim), (z1, lambda z, lim: z <= lim)):
        out = []
        for i, a in enumerate(poly):
            b = poly[(i + 1) % len(poly)]
            ina, inb = keep(a[2], limit), keep(b[2], limit)
            if ina:
                out.append(a)
            if ina != inb:
                f = (limit - a[2]) / (b[2] - a[2])
                out.append(tuple(a[k] + f * (b[k] - a[k]) for k in range(3)))
        poly = out
        if not poly:
            break
    return poly


def to_gt(xy, origin):
    ox, oy, oyaw = origin
    c, s = math.cos(oyaw), math.sin(oyaw)
    d = xy - np.array([ox, oy])
    return np.stack([c * d[..., 0] + s * d[..., 1], -s * d[..., 0] + c * d[..., 1]], axis=-1)


def band_segments(world, origin, z0, z1):
    """높이 띠에 걸치는 조각의 변들 → (segments (N,4) 참값 좌표, 이름 배열). 1 mm 단위로 중복을 없앤다."""
    seen, segs, names = set(), [], []
    for name, tris in world['objects'].items():
        for tri in tris:
            poly = clip_z(tri, z0, z1)
            if len(poly) < 2:
                continue
            xy = to_gt(np.array(poly)[:, :2], origin)
            for i in range(len(xy)):
                a, b = xy[i], xy[(i + 1) % len(xy)]
                if np.hypot(*(a - b)) < 1e-4:
                    continue
                key = (name,) + tuple(sorted([(round(a[0], 3), round(a[1], 3)), (round(b[0], 3), round(b[1], 3))]))
                if key not in seen:
                    seen.add(key)
                    segs.append([a[0], a[1], b[0], b[1]])
                    names.append(name)
    return np.array(segs, float).reshape(-1, 4), np.array(names)


class Index:
    """칸 → 그 칸 주변에 있을 수 있는 선분 번호."""

    def __init__(self, segs, reach):
        self.cells = {}
        for i, (ax, ay, bx, by) in enumerate(segs):
            for cx in range(int(math.floor((min(ax, bx) - reach) / CELL_M)), int(math.floor((max(ax, bx) + reach) / CELL_M)) + 1):
                for cy in range(int(math.floor((min(ay, by) - reach) / CELL_M)), int(math.floor((max(ay, by) + reach) / CELL_M)) + 1):
                    self.cells.setdefault((cx, cy), []).append(i)
        self.cells = {k: np.array(v) for k, v in self.cells.items()}

    def near(self, x, y):
        return self.cells.get((int(math.floor(x / CELL_M)), int(math.floor(y / CELL_M))))


def run_origin(run):
    """run의 참값 기준점 (x, y, yaw) 또는 None."""
    try:
        text = (Path(run) / 'edge.log').read_text(errors='replace')
    except OSError:
        return None
    found = set(re.findall(r'Locked initial GT world origin: x0=(-?[\d.]+), y0=(-?[\d.]+), yaw0=(-?[\d.]+)', text))
    return tuple(float(v) for v in found.pop()) if len(found) == 1 else None


def static_contact(gt, world, origin, cache=None):
    """참값 전체 구간에서 벽·가구와의 접촉. {외형: {status, separation_m, lower_bound_m, object, t, near: {물체: 최소}}}"""
    rows, problem = gt
    if rows is None or origin is None:
        return {name: {'status': 'DATA_INVALID', 'reason': problem or 'NO_GT_ORIGIN'} for name in PARTS}
    arr = np.array([r[:4] for r in rows])
    moved = np.hypot(np.diff(arr[:, 1]), np.diff(arr[:, 2])) if len(arr) > 1 else np.empty(0)
    dt = np.diff(arr[:, 0]) if len(arr) > 1 else np.empty(0)
    unseen = np.array([J.unseen_s(a, b) for a, b in zip(arr, arr[1:])])
    bad = None
    if len(arr) < J.MIN_SAMPLES:
        bad = 'FEW_SAMPLES'
    elif ((dt > J.MAX_GAP_S) & (moved > 0.005)).any():
        bad = 'GAP_WHILE_MOVING:%.2f' % dt[(dt > J.MAX_GAP_S) & (moved > 0.005)].max()
    elif moved.max() > J.MAX_STEP_M:
        bad = 'JUMP:%.3f' % moved.max()
    if bad:
        return {name: {'status': 'DATA_INVALID', 'reason': bad} for name in PARTS}
    out = {}
    for outline_name, parts in PARTS.items():
        sep = np.full(len(arr), np.inf)
        who = np.full(len(arr), '', dtype=object)
        near = {}
        for _, rect, z0, z1 in parts:
            key = (outline_name, z0, z1, origin)
            if cache is not None and key in cache:
                segs, names, index = cache[key]
            else:
                segs, names = band_segments(world, origin, z0, z1)
                index = Index(segs, corner_radius(rect) + WATCH_M)
                if cache is not None:
                    cache[key] = (segs, names, index)
            last = None
            for i, (_, x, y, yaw) in enumerate(arr):
                if last is not None and x == last[0] and y == last[1] and yaw == last[2]:
                    d, n = last[3], last[4]
                else:
                    ids = index.near(x, y)
                    if ids is None:
                        d, n = np.inf, ''
                    else:
                        all_d = distances(segs[ids], x, y, yaw, rect)
                        k = int(all_d.argmin())
                        d, n = float(all_d[k]), str(names[ids[k]])
                        for j in np.nonzero(all_d < 0.05)[0]:
                            obj = str(names[ids[j]])
                            near[obj] = min(near.get(obj, 1.0), float(all_d[j]))
                    last = (x, y, yaw, d, n)
                if d < sep[i]:
                    sep[i], who[i] = d, n
        rate = J.V_BOUND + corner_radius(OUTLINES[outline_name]) * J.W_BOUND
        capped = np.minimum(sep, WATCH_M)
        floor = np.maximum(0.0, np.minimum(capped[:-1], capped[1:]) - rate * unseen / 2)
        i = int(capped.argmin())
        low = float(min(floor.min(), capped.min()))
        status = 'CONTACT' if capped[i] <= J.CONTACT_M else 'NEAR' if capped[i] <= J.CLEAR_MIN_M else \
            'UNCERTAIN_GAP' if low <= J.CLEAR_MIN_M else 'CLEAR'
        out[outline_name] = {'status': status, 'separation_m': float(capped[i]), 'lower_bound_m': low,
                             'object': who[i] if capped[i] < WATCH_M else None, 't': float(arr[i, 0]),
                             'pose': [float(v) for v in arr[i, 1:4]], 'near_below_5cm': near,
                             'capped_at_m': WATCH_M}
    return out
