"""오프라인 근사 필터와 이전 실제 ekf_node(3.6.0) 결과 대조. 같은 사건, E0(고정)·A(적응). 사용(저장소 루트): python3 -s -B <이 파일>"""
import math, pickle, sys
from collections import deque
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
OLD = HERE.parents[1] / 'd22_rgbd_vo_20261201_C6v1/ekf_slip'
sys.path.insert(0, str(OLD / 'tools')); sys.path.insert(0, str(HERE))
import common as C, filt


def run(ev, variant):
    core = C.core.Adapter('full'); f = filt.Filt(); rec = []
    w, ic = deque(), deque(); flag, up, dn, prev = False, 0, 0, None
    for pub, st, kind, v in sorted(ev, key=lambda e: (e[1], e[0])):
        ns = int((1000 + st) * 1e9); now = ns; rx = st
        if kind == 'info':
            core.scan(ns, None if not math.isfinite(v) else float(v))
        elif kind == 'wheel':
            o = core.wheel(ns, now, rx, float(v[0]), float(v[1]))
            if o:
                w.append((ns * 1e-9, v[0]))
                while w and ns * 1e-9 - w[0][0] > 2: w.popleft()
                f.update(st, [3, 4], [o['vx'], o['vy']], [1.0 if (variant == 'A' and flag) else o['var_vx'], o['var_vy']])
        elif kind == 'imu':
            o = core.imu(ns, now, rx, float(v))
            if o: f.update(st, [5], [o['wz']], [o['var_wz']])
        else:
            o = core.icp(ns, now, rx, float(v[0]), float(v[1]), float(v[2]))
            if o:
                h = ns * 1e-9; ic.append((h, v[0]))
                while ic and h - ic[0][0] > 2: ic.popleft()
                if variant == 'A':
                    if prev is not None and h - prev > 0.35 or core.degenerate: flag, up, dn = False, 0, 0
                    prev = h
                    ws = [s for t, s in w if h - 0.6 < t <= h + 0.02]; i_ = [s for t, s in ic if h - 0.6 < t <= h + 1e-6]
                    if not core.degenerate and len(ws) >= 5 and len(i_) >= 4:
                        e = abs(np.mean(ws)) - abs(np.mean(i_)); use = abs(np.mean(ws)) >= 0.05 and e > 0.08
                        up, dn = (up + 1, 0) if use else (0, dn + 1)
                        if not flag and up >= 2: flag = True
                        elif flag and dn >= 2: flag = False
                f.update(st, [3, 5], [o['vx'], o['wz']], [o['var_vx'], o['var_wz']], gate=5.0 if variant == 'E0' else None)
        rec.append((st, f.s[0], f.s[1]))
    return np.array(rec)


for job in ('synth', 'inject'):
    sc = pickle.load(open(OLD / 'runs/scen_r1' / (job + '.pkl'), 'rb'))
    for v in ('E0', 'A'):
        real = pickle.load(open(OLD / 'runs' / ('r1_%s_%s' % (job, v)) / 'result.pkl', 'rb'))
        r = np.array(real['rec']); r[:, 0] -= real['t0']
        mine = run(sc['ev'], v)
        mv = lambda q, a, b: math.hypot(np.interp(b, q[:, 0], q[:, 1]) - np.interp(a, q[:, 0], q[:, 1]), np.interp(b, q[:, 0], q[:, 2]) - np.interp(a, q[:, 0], q[:, 2]))
        d = []
        for m in sc['marks']:
            if job == 'synth' and (m['name'] in ('warm', 'rotate') or (m['name'][0] == 'r' and m['name'][1:].isdigit())): continue
            a, b = m['a'], m['b'] + 0.5
            d.append((mv(r, a, b), mv(mine, a, b), m['name'][:34]))
        x = np.array([(p, q) for p, q, _ in d])
        print('%s %s: 구간 %d, 실제 ekf_node 중앙 %.3f / 근사 %.3f, 구간별 |차| 중앙 %.4f 최대 %.4f m' % (job, v, len(d), np.median(x[:, 0]), np.median(x[:, 1]), np.median(np.abs(x[:, 0] - x[:, 1])), np.abs(x[:, 0] - x[:, 1]).max()))
        if job == 'synth':
            for p, q, n in d: print('    %-34s node %.3f 근사 %.3f' % (n, p, q))
