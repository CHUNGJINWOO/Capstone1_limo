#!/usr/bin/env python3
"""12-04 실차 기록의 스캔을 저장 지도에 정합(오프라인, 원본 읽기만). AMCL 자세를 초기값으로 한 '전역 AMCL + ICP 정밀 보정' 확인.
사용(ROS 불필요): real2d.py <새 출력 json>

학습 메모
  * 참값이 없다. 보는 것: ① 정합 뒤 지도 일치 지표(fit, ray) 변화 ② 보정 크기 ③ 흩뜨린 초기값 6개가 같은 곳에 모이는지(반복성)
    ④ AMCL 이 틀려 있던 구간(p2 앞부분)에서 ICP 가 혼자 고치는지, 틀린 곳에서 '그럴듯하게' 머무는지.
  * 반복성이 높다는 것은 정확하다는 뜻이 아니다(틀린 골짜기에 똑같이 빠져도 반복성은 높다).
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.dont_write_bytecode = True
H = Path(__file__).resolve().parent
sys.path.insert(0, str(H))
sys.path.insert(0, str(H.parent / 'tools'))
import reg2d  # noqa: E402
from initpose import load_map, Localizer  # noqa: E402
from refpose import comp  # noqa: E402

ROOT = H.parents[2]
PRIV = ROOT / 'local_data/d41_loc_1205'
BL = (0.103, 0.0, 0.0)


def load(run, variant):
    z = np.load(PRIV / run / variant / 'result.npz', allow_pickle=False)
    mapdir = (H.parent / 'runs' / run / variant / 'variant.txt').read_text().split()[1]
    return z, ROOT / mapdir


def samples(z, every=5.0, t_max=None):
    mo, ob, st, S = z['mo'], z['ob'][np.argsort(z['ob'][:, 1])], z['scan_t'], z['scans']
    oyaw = np.unwrap(ob[:, 4])
    t0, last, i = st[0, 0], -1e9, -1
    for k in range(len(st)):
        tr, ts, amin, ainc, rmin, rmax = st[k]
        while i + 1 < len(mo) and mo[i + 1, 0] <= tr:
            i += 1
        if i < 0 or tr - last < every or (t_max and tr - t0 > t_max):
            continue
        last = tr
        o = (np.interp(ts, ob[:, 1], ob[:, 2]), np.interp(ts, ob[:, 1], ob[:, 3]), float(reg2d.wrap(np.interp(ts, ob[:, 1], oyaw))))
        r = S[k].astype(np.float64)
        a = amin + np.arange(r.size) * ainc
        ok = np.isfinite(r) & (r > max(rmin, 0.15)) & (r < min(rmax * .98, 9.5))
        if ok.sum() < 40:
            continue
        yield tr - t0, comp(tuple(mo[i, 2:5]), o), r[ok], a[ok]


def metrics(loc, pose, r, a):
    l = comp(pose, BL)
    return loc.ratio(l[0], l[1], l[2], r, a), loc.ray(l[0], l[1], l[2], r, a)


def dist(p, q):
    return math.hypot(p[0] - q[0], p[1] - q[1]), abs(math.degrees(reg2d.wrap(p[2] - q[2])))


def main():
    out = {}
    for mapname in ('self', 'cross'):
        run = 'main_r1' if mapname == 'self' else 'main_r2'
        z, mapdir = load(run, f'{mapname}_amcl_p0')
        occ, free, res, origin = load_map(mapdir)
        loc = Localizer(occ, free, res, origin, base_laser=BL)
        w, c = np.nonzero(occ)
        tgt = reg2d.Target(np.stack([origin[0] + (c + .5) * res, origin[1] + (w + .5) * res], 1))
        good = {}
        for phase, variant, t_max in (('refine_p0', f'{mapname}_amcl_p0', None), ('from_wrong_p2', f'{mapname}_amcl_p2', 140.0)):
            zz, _ = load(run, variant)
            rows = {m: [] for m in reg2d.METHODS}
            base_rows = []
            rng = np.random.default_rng(7)
            for t, pose, r, a in samples(zz, 5.0 if phase == 'refine_p0' else 4.0, t_max):
                src = np.stack([0.103 + r * np.cos(a), r * np.sin(a)], 1)
                f0, y0 = metrics(loc, pose, r, a)
                base_rows.append((t, f0, y0))
                perts = [(pose[0] + 0.15 * math.cos(th), pose[1] + 0.15 * math.sin(th), pose[2] + s * math.radians(8))
                         for th, s in zip(rng.uniform(-math.pi, math.pi, 6), (1, -1, 1, -1, 1, -1))]
                for m in reg2d.METHODS:
                    g = reg2d.register(m, src, tgt, pose)
                    f1, y1 = metrics(loc, g['pose'], r, a)
                    dm, dd = dist(g['pose'], pose)
                    row = dict(t=t, fit=f1, ray=y1, dm=dm, dd=dd, ms=g['ms'], lam=g['lam_min'])
                    if phase == 'refine_p0':
                        good[(m, round(t))] = g['pose']
                        same = [dist(reg2d.register(m, src, tgt, q)['pose'], g['pose']) for q in perts]
                        row['repeat'] = sum(x < 0.05 and y < 2 for x, y in same) / len(same)
                    rows[m].append(row)
            if not base_rows:
                out[f'{mapname}_{phase}'] = dict(status='insufficient')
                continue
            b = np.array(base_rows)
            o = dict(samples=len(b), amcl=dict(fit_p50=round(float(np.median(b[:, 1])), 3), ray_p50=round(float(np.median(b[:, 2])), 3),
                                               frac_fit_ge_060=round(float((b[:, 1] >= .6).mean()), 3)))
            for m, v in rows.items():
                g = lambda k: np.array([x[k] for x in v])
                o[m] = dict(fit_p50=round(float(np.median(g('fit'))), 3), ray_p50=round(float(np.median(g('ray'))), 3),
                            frac_fit_ge_060=round(float((g('fit') >= .6).mean()), 3),
                            corr_m_p50_p95=[round(float(q), 3) for q in np.percentile(g('dm'), (50, 95))],
                            corr_deg_p50_p95=[round(float(q), 2) for q in np.percentile(g('dd'), (50, 95))],
                            ms_p50_p95=[round(float(q), 1) for q in np.percentile(g('ms'), (50, 95))],
                            lam_min_p5_p50=[round(float(q), 3) for q in np.percentile(g('lam'), (5, 50))])
                if phase == 'refine_p0':
                    o[m]['repeat_from_perturbed_mean'] = round(float(g('repeat').mean()), 3)
                    o[m]['frac_samples_all_repeat'] = round(float((g('repeat') == 1).mean()), 3)
            out[f'{mapname}_{phase}'] = o
    return out


if __name__ == '__main__':
    dst = Path(sys.argv[1])
    res = main()
    with open(dst, 'x') as f:
        json.dump(res, f, indent=1)
    for k, v in res.items():
        print('==', k, v.get('samples'))
        for m, x in v.items():
            if isinstance(x, dict):
                print(' ', m, json.dumps(x))
