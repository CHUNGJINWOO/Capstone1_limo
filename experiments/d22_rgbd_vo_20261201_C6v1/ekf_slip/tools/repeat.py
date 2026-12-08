#!/usr/bin/env python3
"""[EKF 분석] E0·A 의 3회 실행(r1~r3) 편차. 사용: python3 -s -B tools/repeat.py runs/scen_r1"""
import math, pickle, sys
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
S = Path(sys.argv[1])
for job in ('synth', 'inject'):
    marks = pickle.load(open(S / (job + '.pkl'), 'rb'))['marks']
    for v in ('E0', 'A'):
        M = []
        for k in ('r1', 'r2', 'r3'):
            d = pickle.load(open(ROOT / 'runs' / ('%s_%s_%s' % (k, job, v)) / 'result.pkl', 'rb'))
            r = np.array(d['rec']); r[:, 0] -= d['t0']
            at = lambda t: np.array([np.interp(t, r[:, 0], r[:, 1]), np.interp(t, r[:, 0], r[:, 2])])
            M.append([float(np.linalg.norm(at(m['b'] + 0.5) - at(m['a']))) for m in marks])
        M = np.array(M)
        sp = M.max(0) - M.min(0)
        i = int(np.argmax(sp))
        print('%-6s %-3s 구간 %d: 3회 최대-최소 중앙값 %.4f m, 최대 %.4f m (%s: %s)' % (job, v, len(marks), np.median(sp), sp[i], marks[i]['name'][:34], ' / '.join('%.3f' % x for x in M[:, i])))
        if job == 'inject':
            print('         실행별 21건 중앙값 / 최대: ' + ' | '.join('%.3f/%.3f' % (np.median(x), x.max()) for x in M))
