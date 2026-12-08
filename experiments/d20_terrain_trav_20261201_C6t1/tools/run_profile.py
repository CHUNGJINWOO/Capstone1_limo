#!/usr/bin/env python3
"""경사로·계단·단·낙하 구분의 혼동표(합성). 사용: python3 -B tools/run_profile.py <run_id>

가장 나쁜 오류는 계단·낙하를 경사로나 평지로 부르는 것이다. 그 수를 따로 센다."""
import json
import math
import sys
from collections import Counter, defaultdict
from multiprocessing import Pool
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'terrain'))
sys.path.insert(0, str(ROOT / 'tools'))
import analyze as A                      # noqa: E402
import geometry as G                     # noqa: E402
import profile_shape as S                # noqa: E402
import synth                             # noqa: E402

T = synth.T


HOLDOUT = False                     # True: 규칙을 고칠 때 쓰지 않은 값들(각도·단높이·디딤판·시작 거리·장착)


def cases():
    """(참 종류, 이름, 지형)."""
    ang, starts, risers, treads, edges, drops = (4, 6, 8, 10, 15), (0.6, 0.85), (0.03, 0.04, 0.05, 0.07, 0.10, 0.15), (0.20, 0.30, 0.40), (0.65, 0.85), (0.05, 0.10, 0.30)
    if HOLDOUT:
        ang, starts, risers, treads, edges, drops = (5, 7, 9, 12), (0.7, 0.95), (0.035, 0.045, 0.06, 0.085, 0.12), (0.25, 0.35), (0.72, 0.97), (0.07, 0.18)
    out = [('FLAT', 'flat', synth.flat)]
    for a in ang:
        for x0 in starts:
            out.append(('RAMP_UP', 'ramp_up_%d_at%.2f' % (a, x0), lambda x, y, a=a, x0=x0: T(a) * np.maximum(0, x - x0)))
            out.append(('RAMP_DOWN', 'ramp_dn_%d_at%.2f' % (a, x0), lambda x, y, a=a, x0=x0: -T(a) * np.maximum(0, x - x0)))
    for r in risers:
        for t in treads:
            for e in edges:
                f = lambda x, y, r=r, t=t, e=e: r * np.clip(np.floor((x - e) / t) + 1, 0, 4)
                out.append(('STAIRS_UP', 'st_up_%d_%d_at%.2f' % (r * 100, t * 100, e), f))
                out.append(('STAIRS_DOWN', 'st_dn_%d_%d_at%.2f' % (r * 100, t * 100, e), lambda x, y, f=f: -f(x, y)))
    for h in drops:
        for e in edges:
            out.append(('DROP', 'drop_%d_at%.2f' % (h * 100, e), lambda x, y, h=h, e=e: np.where(x > e, -h, 0.0)))
    for h in ((0.035, 0.06) if HOLDOUT else (0.04, 0.08)):
        out.append(('STEP_UP', 'step_up_%d' % (h * 100), lambda x, y, h=h: np.where(x > 0.8, h, 0.0)))
        out.append(('OBSTACLE', 'box_%d' % (h * 100), lambda x, y, h=h: np.where((x > 0.8) & (x < 0.95) & (np.abs(y) < 0.25), h, 0.0)))
    return out


# 참 종류별로 옳다고 보는 출력
OK = {'FLAT': {S.FLAT}, 'RAMP_UP': {S.RAMP_UP}, 'RAMP_DOWN': {S.RAMP_DOWN}, 'STAIRS_UP': {S.STAIRS_UP}, 'STAIRS_DOWN': {S.STAIRS_DOWN},
      'DROP': {S.DOWN_UNRESOLVED, S.STEP_DOWN}, 'STEP_UP': {S.STEP_UP}, 'OBSTACLE': {S.OBSTACLE, S.STEP_UP}}
# 덜 말했지만 틀리지 않은 출력(첫 단만 보임, 아랫단 안 보임 등)
PARTIAL = {'STAIRS_UP': {S.STEP_UP, S.UNDETERMINED, S.OBSTACLE}, 'STAIRS_DOWN': {S.STEP_DOWN, S.DOWN_UNRESOLVED, S.UNDETERMINED, S.FLAT_THEN_UNKNOWN},
           'RAMP_UP': {S.UNDETERMINED}, 'RAMP_DOWN': {S.UNDETERMINED, S.DOWN_UNRESOLVED, S.FLAT_THEN_UNKNOWN}, 'DROP': {S.UNDETERMINED, S.FLAT_THEN_UNKNOWN},
           'STEP_UP': {S.UNDETERMINED}, 'OBSTACLE': {S.UNDETERMINED}, 'FLAT': {S.UNDETERMINED}}


def one(job):
    h, pitch, k, seed = job
    p = A.Params()
    cam = G.default_camera(h, pitch)
    truth, name, f = cases()[k]
    depth, up, _ = synth.render(f, cam, noise=0.003, dropout=0.02, seed=seed)
    r = A.analyze(depth, cam, p, up=up)
    c = S.classify(r, p)
    shape = c['shape']
    g = 'correct' if shape in OK[truth] else 'partial' if shape in PARTIAL.get(truth, ()) else 'wrong'
    danger = truth in ('STAIRS_UP', 'STAIRS_DOWN', 'DROP', 'STEP_UP', 'OBSTACLE') and shape in (S.FLAT, S.RAMP_UP, S.RAMP_DOWN)
    return dict(truth=truth, name=name, cam=[h, pitch], seed=seed, grade=g, dangerous=danger,
                hazard_cells=int((r['cost'] == A.LETHAL).sum()), **c)


def main():
    out = ROOT / 'runs' / sys.argv[1]
    out.mkdir(exist_ok=False)
    global HOLDOUT
    HOLDOUT = '--holdout' in sys.argv                    # fork 방식 Pool이 이 값을 물려받는다
    mounts = ((0.19, 0.06), (0.178, 0.02)) if HOLDOUT else ((0.185, 0.04), (0.20, 0.09))
    jobs = [(h, pitch, k, seed) for h, pitch in mounts for k in range(len(cases())) for seed in ((5, 6) if HOLDOUT else (0, 1))]
    with Pool(6) as pool:
        rows = pool.map(one, jobs, chunksize=4)
    table, grade = defaultdict(Counter), defaultdict(Counter)
    for r in rows:
        table[r['truth']][r['shape']] += 1
        grade[r['truth']][r['grade']] += 1
        grade[r['truth']]['dangerous'] += int(r['dangerous'])
    (out / 'results.json').write_text(json.dumps({'rows': rows, 'confusion': table, 'grade': grade}, indent=1, default=str))
    lines = ['%-12s %5s %7s %7s %6s %9s | 출력 분포' % ('truth', 'n', 'correct', 'partial', 'wrong', 'dangerous')]
    for t, c in table.items():
        g = grade[t]
        lines.append('%-12s %5d %7d %7d %6d %9d | %s' % (t, sum(c.values()), g['correct'], g['partial'], g['wrong'], g['dangerous'], dict(c)))
    bad = [r for r in rows if r['dangerous']]
    lines.append('dangerous cases: %d' % len(bad))
    lines += ['  %s cam %s seed %d -> %s hazard_cells %d' % (r['name'], r['cam'], r['seed'], r['shape'], r['hazard_cells']) for r in bad[:25]]
    (out / 'results.txt').write_text('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
