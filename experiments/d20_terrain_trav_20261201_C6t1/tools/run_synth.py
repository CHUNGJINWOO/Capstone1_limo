#!/usr/bin/env python3
"""합성 장면 평가. 사용: python3 -B tools/run_synth.py <run_id> [--set base|robust]

산출: runs/<run_id>/results.json, results.txt, png/<장면>.png. 기존 run_id 폴더가 있으면 거부(덮어쓰지 않음).
판정 기준(칸 단위, 정답은 장면의 해석식):
  false_safe  : 위험 요소가 있는 칸인데 cost=FREE 로 낸 비율  ← 가장 중요
  detect      : 위험 칸 중 LETHAL 비율(모름 UNKNOWN 은 위험으로 세지 않음)
  safe_free   : 안전 평지 칸 중 FREE 비율(경사 장면은 SLOPE 인정 비율)
  false_alarm : 안전 칸 중 LETHAL 비율
  관측 범위: 격자 중 BLIND 가 아닌 칸만 분모에 넣는다.
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'terrain'))
sys.path.insert(0, str(ROOT / 'tools'))
import analyze as A                      # noqa: E402
import geometry as G                     # noqa: E402
import synth                             # noqa: E402

COLORS = {A.INVALID: (60, 0, 60), A.BLIND: (40, 40, 40), A.NO_DATA: (130, 130, 130), A.OCCLUDED: (95, 95, 140), A.GROUND: (40, 170, 60),
          A.SLOPE: (220, 200, 40), A.ROUGH: (200, 120, 30), A.RAISED: (220, 40, 40), A.LOWERED: (40, 80, 230), A.SEE_BELOW: (30, 200, 230),
          A.DETACHED: (170, 80, 170), A.PARTIAL: (150, 190, 150)}


def ground_truth(sc, frame, p, floor_z=0.0, sub=5):
    """칸별 (위험 여부, 안전면의 몸체 기준 높이). 칸 안을 sub×sub로 표본화."""
    r_wb, p0 = frame
    xs, ys = A.cell_centers(p)
    nx, ny = len(xs), len(ys)
    off = (np.arange(sub) + 0.5) / sub * p.cell - p.cell / 2
    bx = (xs[:, None] + off[None, :]).ravel()
    by = (ys[:, None] + off[None, :]).ravel()
    gx, gy = np.meshgrid(bx, by, indexing='ij')
    # 몸체 (x, y)에 해당하는 세계 지점: 안전면 위의 점을 반복으로 찾는다
    bz = np.zeros_like(gx)
    for _ in range(6):
        w = np.stack((gx, gy, bz), -1) @ r_wb.T + p0
        zs = sc['safe'](w[..., 0], w[..., 1])
        bz += (zs - w[..., 2]) / max(r_wb[2, 2], 0.5)
    w = np.stack((gx, gy, bz), -1) @ r_wb.T + p0
    dev = np.abs(sc['f'](w[..., 0], w[..., 1]) - sc['safe'](w[..., 0], w[..., 1]))
    dev = dev.reshape(nx, sub, ny, sub)
    return dev.max(axis=(1, 3)) > 0.015


def metrics(r, hazard_gt, sc, p):
    seen = r['cls'] != A.BLIND
    h, s = hazard_gt & seen, ~hazard_gt & seen
    free, lethal = r['cost'] == A.FREE, r['cost'] == A.LETHAL
    ratio = lambda a, b: None if b.sum() == 0 else round(float((a & b).sum() / b.sum()), 4)
    xs, ys = A.cell_centers(p)
    lane = np.abs(ys) <= 0.19
    m = {'hazard_cells': int(h.sum()), 'safe_cells': int(s.sum()), 'false_safe': ratio(free, h), 'false_safe_cells': int((free & h).sum()),
         'detect': ratio(lethal, h), 'safe_free': ratio(free, s), 'safe_ground_or_slope': ratio(np.isin(r['cls'], (A.GROUND, A.SLOPE)), s),
         'false_alarm': ratio(lethal, s)}
    gt_rows = np.nonzero(hazard_gt[:, lane].any(1))[0]
    m['gt_first_hazard_x'] = None if len(gt_rows) == 0 else round(float(xs[gt_rows[0]] - p.cell / 2), 3)
    beyond = np.zeros_like(h)
    if len(gt_rows):
        beyond[gt_rows[0]:, lane] = True
    m['free_cells_at_or_beyond_first_hazard_in_lane'] = int((free & beyond & hazard_gt).sum())
    if sc['slope'] is not None:
        start = sc.get('slope_from', 0.0) + 0.15
        sel = np.isfinite(r['slope_long']) & (xs[:, None] >= start) & lane[None, :]
        if sel.sum() >= 10:
            el = r['slope_long'][sel] - sc['slope'][0]
            ec = r['slope_cross'][sel] - sc['slope'][1]
            m['slope_cells'] = int(sel.sum())
            m['slope_long_median_deg'] = round(float(np.median(r['slope_long'][sel])), 2)
            m['slope_cross_median_deg'] = round(float(np.median(r['slope_cross'][sel])), 2)
            m['slope_long_abs_err_p90_deg'] = round(float(np.percentile(np.abs(el), 90)), 2)
            m['slope_cross_abs_err_p90_deg'] = round(float(np.percentile(np.abs(ec), 90)), 2)
        else:
            m['slope_cells'] = int(sel.sum())
    return m


def draw(r, hazard_gt, p, title, path, scale=10):
    nx, ny = r['cls'].shape
    img = Image.new('RGB', (ny * scale * 3 + 20, nx * scale + 28), (255, 255, 255))
    d = ImageDraw.Draw(img)
    d.text((4, 2), title, fill=(0, 0, 0))
    for panel, label in enumerate(('class', 'cost', 'truth')):
        x0 = panel * (ny * scale + 10)
        d.text((x0 + 4, 14), label, fill=(0, 0, 0))
        for i in range(nx):
            for j in range(ny):
                if label == 'class':
                    c = COLORS[int(r['cls'][i, j])]
                elif label == 'cost':
                    c = {A.FREE: (255, 255, 255), A.LETHAL: (0, 0, 0), A.UNKNOWN: (150, 150, 150)}[int(r['cost'][i, j])]
                else:
                    c = (200, 60, 60) if hazard_gt[i, j] else (225, 235, 225)
                px = x0 + (ny - 1 - j) * scale                 # 왼쪽(+y)이 화면 왼쪽
                py = 28 + (nx - 1 - i) * scale                 # 먼 곳이 위
                d.rectangle([px, py, px + scale - 1, py + scale - 1], fill=c)
    img.save(path)


def evaluate(name, sc, p, true_cam, used_cam, use_gravity=True, seed=0, gravity_error_deg=0.0, draw_to=None):
    depth, up, frame = synth.render(sc['f'], true_cam, noise=sc.get('noise', 0.003), dropout=sc.get('dropout', 0.02),
                                    invalid_region=sc.get('invalid_region'), seed=seed)
    if gravity_error_deg:
        up = G.rot_y(math.radians(gravity_error_deg)) @ up
    rays = used_cam.rays(p.stride)
    t0 = time.perf_counter()
    r = A.analyze(depth, used_cam, p, up=up if use_gravity else None, rays=rays)
    dt = time.perf_counter() - t0
    hz = ground_truth(sc, frame, p)
    m = metrics(r, hz, sc, p)
    m.update(summary=r['summary'], expected_shape=sc['kind'], analyze_ms=round(dt * 1000, 2))
    if draw_to:
        draw(r, hz, p, name, draw_to)
    return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run_id')
    ap.add_argument('--set', default='base', choices=('base', 'robust'))
    ap.add_argument('--stride', type=int, default=2)
    ap.add_argument('--group', default='', help='robust에서 이 접두사의 조건만(mount, pitch_err/height_err/gravity_err, seed)')
    a = ap.parse_args()
    out = ROOT / 'runs' / a.run_id
    out.mkdir(parents=False, exist_ok=False)
    (out / 'png').mkdir()
    p = A.Params(stride=a.stride)
    cam = G.default_camera(height=0.185, pitch_down=0.04)
    S = synth.scenes()
    res = {}
    if a.set == 'base':
        for name, sc in S.items():
            res[name] = evaluate(name, sc, p, cam, cam, draw_to=out / 'png' / (name + '.png'))
            if sc['slope'] is not None and any(sc['slope']):
                res[name + '__no_imu'] = evaluate(name, sc, p, cam, cam, use_gravity=False)
    else:
        pick = ('flat', 'ramp_up_10', 'ramp_down_10', 'on_ramp_up_10', 'stairs_up_05_30', 'stairs_down_10_30', 'drop_30', 'drop_06', 'hole',
                'box_03', 'box_05')
        cases = []
        for h in (0.17, 0.20):
            for pitch in (0.0, 0.10):
                cases.append(('mount_h%.2f_p%.2f' % (h, pitch), dict(true=G.default_camera(h, pitch), used=G.default_camera(h, pitch))))
        for dp in (-2.0, -1.0, 1.0, 2.0):
            cases.append(('pitch_err_%+.0fdeg' % dp, dict(true=G.default_camera(0.185, 0.04 + math.radians(dp)), used=cam)))
        for dh in (-0.02, 0.02):
            cases.append(('height_err_%+.0fmm' % (dh * 1000), dict(true=G.default_camera(0.185 + dh, 0.04), used=cam)))
        for g in (-3.0, 3.0):
            cases.append(('gravity_err_%+.0fdeg' % g, dict(true=cam, used=cam, g=g)))
        for seed in (1, 2, 3):
            cases.append(('seed_%d' % seed, dict(true=cam, used=cam, seed=seed)))
        if a.group:
            cases = [(n, c) for n, c in cases if n.startswith(tuple(a.group.split(',')))]
        for case, c in cases:
            for name in pick:
                res['%s/%s' % (case, name)] = evaluate(name, S[name], p, c['true'], c['used'], seed=c.get('seed', 0),
                                                       gravity_error_deg=c.get('g', 0.0))
    meta = {'set': a.set, 'params': p.__dict__, 'camera': {'height': 0.185, 'pitch_down': 0.04, 'intrinsics': G.INTRINSICS_1127},
            'numpy': np.__version__}
    (out / 'results.json').write_text(json.dumps({'meta': meta, 'results': res}, indent=1, default=str))
    cols = ('false_safe_cells', 'false_safe', 'detect', 'safe_free', 'safe_ground_or_slope', 'false_alarm', 'gt_first_hazard_x')
    lines = ['%-36s %s | state shape first_hazard | slope(long,cross)' % ('scene', ' '.join(cols))]
    for name, m in res.items():
        s = m['summary']
        slope = '%s,%s' % (m.get('slope_long_median_deg'), m.get('slope_cross_median_deg')) if 'slope_long_median_deg' in m else '-'
        lines.append('%-36s %s | %s %s %s | %s' % (name, ' '.join(str(m[c]) for c in cols), s['state'], s.get('shape'),
                                                s.get('first_hazard_x_m'), slope))
    t = [m['analyze_ms'] for m in res.values()]
    lines.append('analyze_ms median %.1f p95 %.1f (stride %d)' % (np.median(t), np.percentile(t, 95), a.stride))
    (out / 'results.txt').write_text('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
