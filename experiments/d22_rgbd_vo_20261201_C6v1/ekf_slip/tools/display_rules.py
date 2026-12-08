#!/usr/bin/env python3
"""[EKF 분석] 표시 전용 '불확실' 규칙의 평가(제어·EKF·STALL 에 쓰지 않음). rosbag 읽기 전용.
수준: U1 관측 불가(전방 정보 < 0.01 이고 바퀴가 움직임) · U2 급한 불일치(후보 A: 0.6 s 평균 초과 > 0.08, 2표본) ·
      U3 부분 불일치(관측 가능, 앞 T 초의 ICP 속력 합 / 바퀴 속력 합 < r, 바퀴 평균 ≥ 0.05).
U3 값 고르는 규칙(실행 전 고정): 개발 정상 주행의 표시 비율 ≤ 5 % 인 것 가운데 r 가장 큰 것, 같으면 T 가장 짧은 것.
부분 헛돎 모사: 실차 전진 구간(바퀴 ≥0.08 이 8 s 이상)의 뒤 5 s 동안 바퀴 값을 1/비율 배(차체는 바퀴의 '비율'만큼 움직인 셈), ICP·스캔은 실측.
사용(저장소 루트, ROS source 뒤): python3 -s -B <이 파일> <새 결과 파일>"""
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import common as C

T_SET, R_SET = (1.0, 2.0, 3.0), (0.5, 0.6, 0.7, 0.8)
RATIOS = (0.0, 0.25, 0.5, 0.7, 0.85)


def prep(p):
    d = C.read(p)
    info = dict(zip(np.round(d['info'][:, 0], 6), d['info'][:, 2]))
    w, icp = d['wheel'], d['icp']
    deg = np.array([(lambda i: np.isfinite(i) and i < C.core.LOW_FORWARD_INFO)(info.get(round(h, 6), np.nan)) for h in icp[:, 0]])
    return p, w[:, 0], np.abs(w[:, 2]), icp[:, 0], np.abs(icp[:, 2]), deg


def flags(wt, wv, it, iv, deg, T, r):
    """ICP 표본마다 (평가 대상 여부, U1, U2, U3)."""
    cw = np.concatenate(([0.0], np.cumsum(wv)))
    ci = np.concatenate(([0.0], np.cumsum(iv)))
    out = np.zeros((len(it), 4), bool)
    flag, up, dn = False, 0, 0
    since = 0
    for k, h in enumerate(it):
        if k and h - it[k - 1] > 0.35:
            since, flag, up, dn = k, False, 0, 0
        a, b = np.searchsorted(wt, [h - 0.6, h + 0.02], side='right')
        mw = (cw[b] - cw[a]) / (b - a) if b > a else 0.0
        j = np.searchsorted(it, h - 0.6, side='right')
        if b - a < 5:
            continue
        out[k, 0] = mw >= 0.05
        if deg[k]:
            flag, up, dn = False, 0, 0
            out[k, 1] = mw >= 0.05
            continue
        if k + 1 - j >= 4:
            over = mw >= 0.05 and mw - (ci[k + 1] - ci[j]) / (k + 1 - j) > 0.08
            up, dn = (up + 1, 0) if over else (0, dn + 1)
            flag = True if (not flag and up >= 2) else False if (flag and dn >= 2) else flag
        out[k, 2] = flag
        j = max(np.searchsorted(it, h - T, side='right'), since)
        a = np.searchsorted(wt, h - T, side='right')
        if h - it[j] >= 0.8 * T and b - a >= 20 and not deg[j:k + 1].any():
            mw_t = (cw[b] - cw[a]) / (b - a)
            mi_t = (ci[k + 1] - ci[j]) / (k + 1 - j)
            out[k, 3] = mw_t >= 0.05 and mi_t < r * mw_t
    return out


def normal_stats(data, T, r):
    n = np.zeros(4)
    ep = np.zeros(4)
    for d in data:
        f = flags(*d[1:], T, r)
        m = f[:, 0]
        n[0] += m.sum()
        for c in (1, 2, 3):
            n[c] += (f[:, c] & m).sum()
            x = (f[:, c] & m).astype(int)
            ep[c] += (np.diff(np.concatenate(([0], x))) == 1).sum()
    return n, ep


def segments(data):
    segs = []
    for d in data:
        _, wt, wv, it, iv, deg = d
        t = wt[0] + 1
        while t + 8 < wt[-1]:
            a, b = np.searchsorted(wt, [t, t + 8])
            c, e = np.searchsorted(it, [t, t + 8])
            if (b - a > 300 and wv[a:b].min() >= 0.08 and e - c >= 70 and np.diff(it[c:e]).max() <= 0.2 and not deg[c:e].any()):
                segs.append((d, t))
                t += 8
            else:
                t += 0.5
    return segs


def inject(segs, ratio, T, r):
    hit = {2: [], 3: []}
    for (p, wt, wv, it, iv, deg), t in segs:
        a, b = np.searchsorted(wt, [t - 4, t + 9])
        c, e = np.searchsorted(it, [t - 4, t + 9])
        w2 = wv[a:b].copy()
        sel = (wt[a:b] >= t + 3) & (wt[a:b] < t + 8)
        if ratio > 0:
            w2[sel] = w2[sel] / ratio
            i2 = iv[c:e]
        else:                                   # 비율 0 = 차체 정지: 바퀴는 그대로, ICP 속력을 0 근처 잡음으로
            i2 = iv[c:e].copy()
            s2 = (it[c:e] >= t + 3) & (it[c:e] < t + 8)
            i2[s2] = np.abs(np.random.default_rng(int(t)).normal(0, 0.01, s2.sum()))
        f = flags(wt[a:b], w2, it[c:e], i2, deg[c:e], T, r)
        win = (it[c:e] >= t + 3) & (it[c:e] < t + 8)
        base = flags(wt[a:b], wv[a:b], it[c:e], iv[c:e], deg[c:e], T, r)
        for col in (2, 3):
            if (base[win, col]).any():
                continue                        # 주입 전부터 표시되는 구간은 검출 평가에서 제외
            on = np.where(f[win, col])[0]
            hit[col].append(None if not len(on) else float(it[c:e][win][on[0]] - (t + 3)))
    return hit


def main():
    out = Path(sys.argv[1])
    assert not out.exists()
    with Pool(8) as pool:
        dev = pool.map(prep, C.DEV_DRIVE, chunksize=1)
        held = pool.map(prep, C.HELD_DRIVE, chunksize=1)
    L = ['개발 정상 주행의 표시 비율(바퀴가 움직이는 ICP 표본 중)']
    table = {}
    for T in T_SET:
        for r in R_SET:
            n, ep = normal_stats(dev, T, r)
            table[(T, r)] = n[3] / n[0]
            L.append('  U3 T %.0f r %.1f: %.1f%% (구간 %d)' % (T, r, 100 * n[3] / n[0], ep[3]))
    ok = [k for k, v in table.items() if v <= 0.05]
    T, r = sorted(ok, key=lambda k: (-k[1], k[0]))[0] if ok else (None, None)
    L.append('선택(규칙대로): T=%s r=%s' % (T, r))
    if T is None:
        T, r = 3.0, 0.5
        L.append('  조건을 만족하는 값 없음 → 가장 둔한 (3.0, 0.5) 로 계산만')
    for name, data in (('개발', dev), ('분리', held)):
        n, ep = normal_stats(data, T, r)
        mins = n[0] * 0.1 / 60
        L.append('%s 정상 주행(바퀴 이동 %.1f분): U1 %.1f%% (%.1f회/분) · U2 %.1f%% (%.1f회/분) · U3 %.1f%% (%.1f회/분)' % (
            name, mins, *[x for c in (1, 2, 3) for x in (100 * n[c] / n[0], ep[c] / mins)]))
    for name, data in (('개발', dev), ('분리', held)):
        segs = segments(data)
        L.append('%s 부분 헛돎 주입(전진 구간 %d개, 5 s, 주입 전부터 표시된 구간 제외): 5 s 안 표시 비율 / 지연 중앙값[s]' % (name, len(segs)))
        for ratio in RATIOS:
            h = inject(segs, ratio, T, r)
            cell = []
            for col, nm in ((2, 'U2'), (3, 'U3')):
                v = h[col]
                d = [x for x in v if x is not None]
                cell.append('%s %d/%d (%.0f%%) %s' % (nm, len(d), len(v), 100 * len(d) / max(len(v), 1), '%.1f' % np.median(d) if d else '-'))
            L.append('   실제/바퀴 %.2f: %s' % (ratio, ' · '.join(cell)))
    out.write_text('\n'.join(L) + '\n')
    print('\n'.join(L))


if __name__ == '__main__':
    main()
