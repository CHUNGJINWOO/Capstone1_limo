#!/usr/bin/env python3
"""후보 추출 평가용: 스캔마다 검증 가설 전부(최대 12)와 능선 후보를 남긴다. 사용: python3 -s dump.py <out.json> <scan.npz> [--map x] [--jobs n]"""
import argparse, json, math, sys, time
from multiprocessing import Pool
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent; sys.path.insert(0, str(HERE))
sys.path.append(str(HERE.parents[1] / 'tools'))
from autoloc import Localizer, wrap
from eval import load_map as _lm
import eval as E
E.Localizer = Localizer
STRICT = dict(min_ratio=.90, min_ray=.85, margin=.12)


def one(job):
    i, scan, meta, ref = job
    nb, a0, inc, rmin, rmax = meta; r = scan[:int(nb)]
    res = L.locate(r, a0, inc, rmin, rmax)
    a = a0 + np.arange(r.size) * inc; ok = np.isfinite(r) & (r > .05) & (r < L.p['max_range'])
    out = dict(i=i, status=res['status'], speed=float(ref[6]))
    def mark(h):
        d = {k: round(float(h[k]), 4) for k in ('x', 'y', 'yaw', 'ratio', 'ray', 'score', 'like')}
        if SAME:
            d['err_m'] = round(math.hypot(h['x'] - ref[3], h['y'] - ref[4]), 3); d['err_deg'] = round(abs(math.degrees(wrap(h['yaw'] - ref[5]))), 2)
        return d
    out['verified'] = [mark(h) for h in res.get('verified', [])]
    out['probes'] = [mark(h) for h in res.get('probes', [])]
    if SAME: out['ref_ratio'] = L.ratio(ref[0], ref[1], ref[2], r[ok], a[ok])
    return out


def init(mp, same):
    global L, SAME
    L, SAME = E.load_map(mp), same; L.p.update(STRICT)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('out'); ap.add_argument('scans'); ap.add_argument('--map'); ap.add_argument('--stride', type=int, default=1); ap.add_argument('--jobs', type=int, default=6)
    A = ap.parse_args()
    if Path(A.out).exists(): sys.exit('이미 있음: ' + A.out)
    z = np.load(A.scans); same = A.map is None
    jobs = [(i, z['ranges'][i], z['meta'][i], z['ref'][i]) for i in range(0, len(z['ranges']), A.stride)]
    with Pool(A.jobs, init, (A.map or A.scans, same)) as pool:
        rows = pool.map(one, jobs)
    Path(A.out).write_text(json.dumps(dict(scans=A.scans, map=A.map, strict=STRICT, rows=rows)))
    print(A.out, len(rows))
