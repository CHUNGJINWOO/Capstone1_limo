#!/usr/bin/env python3
"""[EKF 분석] 결과 요약. 사용: python3 -s -B tools/analyze.py runs/scen_r1 r1"""
import math
import pickle
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
S, P = Path(sys.argv[1]), sys.argv[2]
V = ['E0', 'E1', 'W2', 'W5', 'A', 'P']


def load(job, v):
    f = ROOT / 'runs' / ('%s_%s_%s' % (P, job, v)) / 'result.pkl'
    if not f.exists():
        return None
    d = pickle.load(open(f, 'rb'))
    r = np.array(d['rec'])
    r[:, 0] -= d['t0']
    return r, d


def at(r, t):
    return np.array([np.interp(t, r[:, 0], r[:, 1]), np.interp(t, r[:, 0], r[:, 2])])


def seg_move(r, a, b):
    return float(np.linalg.norm(at(r, b) - at(r, a)))


def path_len(r, a=-1e9, b=1e9):
    q = r[(r[:, 0] >= a) & (r[:, 0] <= b)]
    return float(np.hypot(np.diff(q[:, 1]), np.diff(q[:, 2])).sum())


for job in ('synth', 'inject'):
    sc = pickle.load(open(S / (job + '.pkl'), 'rb'))
    res = {v: load(job, v) for v in V}
    if any(x is None for x in res.values()):
        continue
    print('\n== %s: 구간 이동 [m] (구간 시작~끝+0.5 s)' % job)
    print('%-46s %6s %6s ' % ('구간', '참/바퀴', 'ICP') + ''.join('%7s' % v for v in V))
    ic = [e for e in sc['ev'] if e[2] == 'icp']
    for m in sc['marks']:
        if job == 'synth' and (m['name'].startswith('r') and m['name'][1:].isdigit() or m['name'] in ('warm', 'rotate')):
            continue
        a, b = m['a'], m['b'] + 0.5
        if job == 'synth':
            truth = '%.2f/%.2f' % (m['true_len'], m['wheel_len'])
        else:
            truth = '0/%.2f' % m['wheel_len']
        p = np.array([(e[1], e[3][3], e[3][4]) for e in ic if a <= e[1] <= b])
        icp = float(np.linalg.norm(p[-1, 1:] - p[0, 1:])) if len(p) > 1 else float('nan')
        print('%-46s %9s %6.3f ' % (m['name'][:46], truth, icp) + ''.join('%7.3f' % seg_move(res[v][0], a, b) for v in V))
    if job == 'inject':
        for g in ('dev', 'held'):
            ms = [m for m in sc['marks'] if m['group'] == g]
            print('  %-5s %d건 주입 5 s(바퀴 0.70 m) 전진 [m] 중앙값/최대: ' % (g, len(ms)) + ' | '.join(
                '%s %.3f/%.3f' % (v, np.median(x), np.max(x)) for v in V for x in [[seg_move(res[v][0], m['a'], m['b'] + 0.5) for m in ms]]))
            print('        주입 뒤 3 s 시점까지 남은 이동 중앙값: ' + ' | '.join('%s %.3f' % (v, np.median([seg_move(res[v][0], m['a'], m['b'] + 2.9) for m in ms])) for v in V))
    if 'A' in res:
        fl = res['A'][1]['flag']
        t0 = res['A'][1]['t0']
        on = [m for m in sc['marks'] if any(f and m['a'] <= t - t0 <= m['b'] + 0.5 for t, f in fl)]
        first = [next((t - t0 - m['a'] for t, f in fl if f and t - t0 >= m['a']), None) for m in on]
        print('  A 불일치 표시가 켜진 구간:', [(m['name'][:30], None if x is None else round(x, 2)) for m, x in zip(on, first)])

for job in ('resumed', 'run010', 'amfull'):
    res = {v: load(job, v) for v in V}
    if any(x is None for x in res.values()):
        print('\n==', job, '결과 없음:', [v for v in V if res[v] is None])
        continue
    sc = pickle.load(open(S / ({'resumed': 'resumed_dev', 'run010': 'run010_dev', 'amfull': 'amfull_held'}[job] + '.pkl'), 'rb'))
    w = np.array([(e[1], e[3][0]) for e in sc['ev'] if e[2] == 'wheel'])
    ic = np.array([(e[1], e[3][3], e[3][4], e[3][0]) for e in sc['ev'] if e[2] == 'icp'])
    dist_w = float(np.sum(np.abs(0.5 * (w[1:, 1] + w[:-1, 1])) * np.clip(np.diff(w[:, 0]), 0, 0.5)))
    dist_i = float(np.sum(np.abs(0.5 * (ic[1:, 3] + ic[:-1, 3])) * np.clip(np.diff(ic[:, 0]), 0, 0.5)))
    base = res['E0'][0]
    print('\n== 주행 재생 %s (참값 없음) 바퀴 적분 거리 %.2f m, ICP 속도 적분 %.2f m' % (job, dist_w, dist_i))
    for v in V:
        r, d = res[v]
        tt = np.linspace(max(base[0, 0], r[0, 0]), min(base[-1, 0], r[-1, 0]), 1000)
        diff = np.hypot(np.interp(tt, r[:, 0], r[:, 1]) - np.interp(tt, base[:, 0], base[:, 1]), np.interp(tt, r[:, 0], r[:, 2]) - np.interp(tt, base[:, 0], base[:, 2]))
        dist = float(np.sum(np.abs(r[1:, 4]) * np.clip(np.diff(r[:, 0]), 0, 0.5)))
        step = np.hypot(np.diff(r[:, 1]), np.diff(r[:, 2]))
        flag = d['flag']
        extra = ' | A 표시 %.1f%%' % (100 * np.mean([f for _, f in flag])) if flag else ''
        print('  %-3s 속도 적분 %.2f m | E0 대비 위치차 최대 %.3f 끝 %.3f m | 한 출력 최대 계단 %.3f m | 출력 %d, 발행 지연 최대 %.3f s%s' % (
            v, dist, diff.max(), diff[-1], step.max(), len(r), d['late_max'], extra))
