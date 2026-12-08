#!/usr/bin/env python3
"""[Claude-06] harness_fix3 벽·가구 접촉의 독립 확인(d7 읽기만, 1코어).
A. 로봇 외형: 0.29x0.23 직사각형 대신 model.sdf 충돌 형상의 높이별 합(몸체·바퀴·상부). 거리 계산은 선분을 2 mm로 표본화한 별도 식.
   월드 삼각형 읽기(load_world)는 Claude-05 코드를 그대로 쓴다 → 의자 단면은 B에서 따로 확인.
B. 의자·책상의 보이는 형상과 충돌 형상의 LiDAR 높이(0.161 m) 단면 크기(OBJ를 직접 읽어 평면 절단).
C. '명령이 있는데 안 움직인' 0.5 s 창의 비율을 거리 띠별로: <=0.005 / 0.005~0.02 / 0.02~0.05 / >0.05 (가까움 자체의 영향 분리)."""
import collections, json, math, re, sys
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
D7 = HERE.parents[1] / 'd7_c05_stall_restore_cliff_20261130_Q2v7'
REPO = HERE.parents[2]
sys.path.insert(0, str(D7 / 'harness_fix3_1201/tests/gazebo'))
import contact_judge as J, world_geom as W
from geom2d import OUTLINES, distances

world = W.load_world(REPO / 'experiments/office_limo_sim_20261113/office_limo.world', REPO)
BODY = (-0.14, 0.14, -0.065, 0.065)
wheels = lambda hl: [(sx * 0.10 - hl, sx * 0.10 + hl, sy * 0.0925 - 0.0225, sy * 0.0925 + 0.0225) for sx in (-1, 1) for sy in (-1, 1)]
UPPER = [(0.0, 0.138, -0.04, 0.04)]
# (z0, z1, 직사각형들) — 바닥 기준 높이. 바퀴(반지름 0.045)의 앞뒤 반길이는 구간 안 최댓값.
BANDS = [(0.005, 0.015, wheels(0.0335)), (0.015, 0.025, wheels(0.0405)), (0.025, 0.075, [BODY] + wheels(0.045)),
         (0.075, 0.09, [BODY] + wheels(0.0405)), (0.09, 0.125, [BODY]), (0.125, 0.22, UPPER)]
cache = {}


def segs_for(origin, z0, z1):
    k = (origin, z0, z1)
    if k not in cache:
        s, n = W.band_segments(world, origin, z0, z1)
        cache[k] = (s, n, W.Index(s, 0.45))
    return cache[k]


def samp_dist(seg, x, y, yaw, rects):
    """선분 표본점 → 로봇 좌표 → 직사각형들과의 최소 거리."""
    if not len(seg):
        return 9.0
    ln = np.hypot(seg[:, 2] - seg[:, 0], seg[:, 3] - seg[:, 1])
    mid = np.stack([(seg[:, 0] + seg[:, 2]) / 2 - x, (seg[:, 1] + seg[:, 3]) / 2 - y], 1)
    seg = seg[np.hypot(mid[:, 0], mid[:, 1]) - ln / 2 < 0.25]
    if not len(seg):
        return 9.0
    n = np.maximum(2, np.ceil(np.hypot(seg[:, 2] - seg[:, 0], seg[:, 3] - seg[:, 1]) / 0.002).astype(int) + 1)
    f = np.concatenate([np.linspace(0, 1, k) for k in n]); i = np.repeat(np.arange(len(seg)), n)
    px = seg[i, 0] + f * (seg[i, 2] - seg[i, 0]) - x; py = seg[i, 1] + f * (seg[i, 3] - seg[i, 1]) - y
    c, s = math.cos(yaw), math.sin(yaw); u = c * px + s * py; v = -s * px + c * py
    best = 9.0
    for x0, x1, y0, y1 in rects:
        best = min(best, float(np.hypot(np.maximum(np.maximum(x0 - u, u - x1), 0), np.maximum(np.maximum(y0 - v, v - y1), 0)).min()))
    return best


res = json.loads((D7 / 'harness_fix3_1201/results_1201b/recheck.json').read_text()) if False else None
md = (D7 / 'harness_fix3_1201/results_1201b/RECHECK_V3.md').read_text()
touched = re.findall(r'^\| (\S+/runs/\S+) \| CONTACT (\S+) [\d.]+ \|', md, re.M)
print('## A. sim CONTACT %d run: 충돌 형상 합(높이별)으로 다시 계산' % len(touched), flush=True)
agg = collections.Counter()
for name, obj in touched:
    run = D7 / name
    gt, _ = J.read_gt(run / 'gt.csv'); origin = W.run_origin(run)
    a = np.array([r[:4] for r in gt])[::5]
    segs, _, idx = segs_for(origin, 0.005, 0.125)
    cand = []
    for k, (_, x, y, yaw) in enumerate(a):
        ids = idx.near(x, y)
        if ids is not None and distances(segs[ids], x, y, yaw, OUTLINES['sim']).min() <= 0.005:
            cand.append(k)
    best = 9.0; hit = 0
    per_band = collections.Counter()
    for k in cand:
        _, x, y, yaw = a[k]; d_here = 9.0
        for z0, z1, rects in BANDS[:5]:
            s, _, ix = segs_for(origin, z0, z1); ids = ix.near(x, y)
            if ids is None:
                continue
            d = samp_dist(s[ids], x, y, yaw, rects)
            if d < d_here:
                d_here, bz = d, z0
        s, _, ix = segs_for(origin, 0.125, 0.22); ids = ix.near(x, y)
        if ids is not None:
            d_here = min(d_here, samp_dist(s[ids], x, y, yaw, UPPER))
        best = min(best, d_here); hit += d_here <= 0.005
    status = 'CONTACT' if best <= 0.005 else 'NEAR' if best <= 0.01 else 'CLEAR'
    agg[status] += 1
    print('  %-46s %-20s 외형 접촉 표본 %4d(10 Hz) → 형상 합 %-7s 최소 %.4f 접촉 표본 %4d' % (name.replace('/runs/', '/'), obj, len(cand), status, min(best, 9), hit), flush=True)
print('  합계', dict(agg))

print('## B. LiDAR 높이 단면(모델 좌표, z=0.161 m)')
def section(obj, z=0.161):
    pts = []
    for t in obj:
        for i in range(3):
            a, b = t[i], t[(i + 1) % 3]
            if (a[2] - z) * (b[2] - z) < 0:
                f = (z - a[2]) / (b[2] - a[2]); pts.append(a + f * (b - a))
    return np.array(pts)
M = Path.home() / 'rmf_demos_humble/models'
for m in ('OfficeChairBlue', 'OfficeChairGrey', 'AdjTable'):
    sdf = (M / m / 'model.sdf').read_text()
    print('  %s sdf에 pose/scale 태그: %s' % (m, re.findall(r'<(?:pose|scale)>([^<]*)<', sdf)))
    for kind, f in (('visual', '%s.obj' % m), ('collision', '%s_Col.obj' % m)):
        t = W.read_obj(M / m / 'meshes' / f)
        for z in (0.06, 0.161):
            p = section(t, z)
            print('    %-9s z=%.3f %s' % (kind, z, '단면 없음' if not len(p) else 'x %.3f..%.3f (%.3f) y %.3f..%.3f (%.3f)' % (p[:, 0].min(), p[:, 0].max(), np.ptp(p[:, 0]), p[:, 1].min(), p[:, 1].max(), np.ptp(p[:, 1]))))
        v = t.reshape(-1, 3); print('    %-9s 전체 크기 x %.3f y %.3f z %.3f..%.3f' % (kind, np.ptp(v[:, 0]), np.ptp(v[:, 1]), v[:, 2].min(), v[:, 2].max()))

print('## C. 명령이 있는데 안 움직인 0.5 s 창(맵핑 구간), 거리 띠별', flush=True)
win = collections.defaultdict(lambda: [0, 0])
for run in sorted(p for p in D7.glob('*/runs/*') if p.is_dir()):
    gt, _ = J.read_gt(run / 'gt.csv'); origin = W.run_origin(run)
    try:
        ev = [json.loads(l) for l in (run / 'automap_gate_log.jsonl').read_text().splitlines()]
        locked = np.loadtxt(run / 'locked.csv', delimiter=',', ndmin=2)
    except (OSError, ValueError):
        continue
    st = {}
    for e in ev:
        if e.get('type') == 'mapping':
            st.setdefault(e['state'], e['gate_t_wall'])
    if gt is None or origin is None or 'RUNNING' not in st:
        continue
    a = np.array([r[:4] for r in gt]); a = a[(a[:, 0] >= st['RUNNING']) & (a[:, 0] <= st.get('PAUSE_REQUESTED', a[-1, 0]))]
    if len(a) < 100:
        continue
    step = a[::5]; segs, _, idx = segs_for(origin, 0.005, 0.125)
    for i in range(0, len(step), 5):
        t = step[i, 0]; j = int(np.searchsorted(step[:, 0], t + 0.5)); c = locked[(locked[:, 0] >= t) & (locked[:, 0] < t + 0.5)]
        if j >= len(step) or len(c) < 10:
            continue
        cmd, turn = np.abs(c[:, 1]).mean() * 0.5, np.abs(c[:, 2]).mean() * 0.5
        if not (cmd > 0.02 or turn > 0.05):
            continue
        _, x, y, yaw = step[i]; ids = idx.near(x, y)
        d = 9.0 if ids is None else float(distances(segs[ids], x, y, yaw, OUTLINES['sim']).min())
        band = '<=0.005' if d <= 0.005 else '0.005-0.02' if d <= 0.02 else '0.02-0.05' if d <= 0.05 else '>0.05'
        moved = math.hypot(step[j, 1] - step[i, 1], step[j, 2] - step[i, 2]); rot = abs(math.atan2(math.sin(step[j, 3] - step[i, 3]), math.cos(step[j, 3] - step[i, 3])))
        stuck = bool((moved < 0.4 * cmd if cmd > 0.02 else True) and (rot < 0.4 * turn if turn > 0.05 else True))
        kind = '전진' if cmd > 0.02 else '회전만'
        for key in ((band, '전체'), (band, kind)):
            win[key][0] += 1; win[key][1] += stuck
for band in ('<=0.005', '0.005-0.02', '0.02-0.05', '>0.05'):
    print('  %-11s ' % band + ' | '.join('%s %d창 중 %.1f%%' % (k, win[(band, k)][0], 100 * win[(band, k)][1] / max(1, win[(band, k)][0])) for k in ('전체', '전진', '회전만')))
