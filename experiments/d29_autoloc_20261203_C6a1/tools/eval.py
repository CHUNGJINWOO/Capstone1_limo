#!/usr/bin/env python3
"""[Claude-06] 자동 초기 위치 탐색의 실기록 오프라인 평가. 참조 = 같은 실행의 SLAM 추정(실측 참값 아님), 지도 = 그 세션의 최종 /map.
사용: python3 -s eval.py <out.json> <scan.npz> [--map other.npz|map.yaml] [--stride n] [--max n] [--hint R]"""
import argparse, json, math, re, sys, time
from multiprocessing import Pool
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).parent))
from autoloc import Localizer, wrap


def load_map(path):
    path = Path(path)
    if path.suffix == '.npz':
        z = np.load(path)
        return Localizer.from_occupancy(z['grid'], float(z['res']), z['origin'])
    y = {k.strip(): v.strip() for k, v in (l.split(':', 1) for l in path.read_text().splitlines() if ':' in l)}
    d = (path.parent / y['image']).read_bytes(); m = re.match(rb'P5\s+(?:#[^\n]*\s+)*(\d+)\s+(\d+)\s+(\d+)\s', d); w, h, _ = map(int, m.groups())
    px = np.flipud(np.frombuffer(d[m.end():m.end() + w * h], np.uint8).reshape(h, w))
    p = (255 - px.astype(float)) / 255
    return Localizer(p > float(y['occupied_thresh']), p < float(y['free_thresh']), float(y['resolution']), [float(v) for v in y['origin'].strip('[]').split(',')])


def one(job):
    i, scan, meta, ref, hint = job
    nb, a0, inc, rmin, rmax = meta; r = scan[:int(nb)]
    t = time.monotonic()
    res = L.locate(r, a0, inc, rmin, rmax, hint=None if hint is None else (ref[0], ref[1], hint))
    dt = time.monotonic() - t
    a = a0 + np.arange(r.size) * inc; ok = np.isfinite(r) & (r > .05) & (r < L.p['max_range'])
    out = dict(i=i, status=res['status'], reason=res['reason'], sec=round(dt, 2), speed=float(ref[6]),
               ref_ratio=L.ratio(ref[0], ref[1], ref[2], r[ok], a[ok]) if SAME else None)
    if 'best' in res:
        b = res['best']
        out.update(ratio=b['ratio'], ray=b['ray'], score=b['score'], gap=res['gap'], x=b['x'], y=b['y'], yaw=b['yaw'])
        if SAME:
            out['err_m'] = math.hypot(b['x'] - ref[3], b['y'] - ref[4]); out['err_deg'] = abs(math.degrees(wrap(b['yaw'] - ref[5])))
            out['any_hyp_correct'] = any(math.hypot(h['x'] - ref[3], h['y'] - ref[4]) < .5 and abs(wrap(h['yaw'] - ref[5])) < math.radians(15) for h in res['hypotheses'])
    return out


def init(mp, same, pr):
    global L, SAME
    L, SAME = load_map(mp), same
    L.p.update(pr)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('out'); ap.add_argument('scans'); ap.add_argument('--map'); ap.add_argument('--stride', type=int, default=1)
    ap.add_argument('--max', type=int, default=10**9); ap.add_argument('--hint', type=float); ap.add_argument('--params', default='{}'); ap.add_argument('--jobs', type=int, default=6)
    A = ap.parse_args()
    if Path(A.out).exists(): sys.exit('이미 있음: ' + A.out)
    z = np.load(A.scans); same = A.map is None
    idx = list(range(0, len(z['ranges']), A.stride))[:A.max]
    jobs = [(i, z['ranges'][i], z['meta'][i], z['ref'][i], A.hint) for i in idx]; PR = json.loads(A.params)
    with Pool(A.jobs, init, (A.map or A.scans, same, PR)) as pool:
        rows = pool.map(one, jobs)
    import collections
    s = dict(scans=A.scans, map=A.map or '(same session)', hint=A.hint, n=len(rows), status=dict(collections.Counter(q['status'] for q in rows)), sec_median=float(np.median([q['sec'] for q in rows])), sec_max=max(q['sec'] for q in rows))
    if same:
        valid = [q for q in rows if q['ref_ratio'] >= .6]
        good = lambda q: q.get('err_m', 99) < .5 and q.get('err_deg', 999) < 15
        u = [q for q in valid if q['status'] == 'UNIQUE']
        s.update(ref_consistent=len(valid), excluded_ref_inconsistent=len(rows) - len(valid), unique=len(u), unique_correct=sum(map(good, u)), unique_wrong=sum(not good(q) for q in u),
                 best_correct_any_status=sum(map(good, valid)), correct_in_top5=sum(bool(q.get('any_hyp_correct')) for q in valid),
                 err_unique_correct_median=float(np.median([q['err_m'] for q in u if good(q)])) if any(map(good, u)) else None,
                 excluded_unique=sum(q['status'] == 'UNIQUE' for q in rows if q['ref_ratio'] < .6))
    Path(A.out).parent.mkdir(parents=True, exist_ok=True); Path(A.out).write_text(json.dumps(dict(summary=s, params=dict(load_map(A.map or A.scans).p, **PR), rows=rows), indent=1))
    print(json.dumps(s, ensure_ascii=False))
