#!/usr/bin/env python3
"""[Claude-06] net_status.jsonl의 프로브별 상·하한에서 편도 지연을 분리한다(읽기만).
sync_monitor: offset=((t2−t1)+(t3−t4))/2, rtt=(t4−t1)−(t3−t2), bound=offset∓(ceil(rtt/2)+drift).
θ=Edge−Central 시계 차, df=Central 발행→Edge 콜백, db=Edge 발행→Central 콜백이면 hi−drift=df+θ, −lo−drift=db−θ.
따라서 판정값 |offset|+rtt/2+drift = max(df+θ, db−θ)+drift: **양방향 편도가 모두 20 ms 안이어야 통과**. θ는 빠른 프로브(왕복<15 ms)의 offset으로 가늠.
drift 항(프로브 나이×ppm)은 µs~수십 µs라 무시한다. df·db에는 두 끝의 프로세스 대기 시간이 들어 있다(무선만의 값이 아니다)."""
import json, sys
import numpy as np

def probes(path):
    seen, out = set(), []
    for line in open(path):
        if not line.startswith('{'):
            continue
        r = json.loads(line); cs = r['adapter'].get('clock_sync') or {}; hb = cs.get('hb') or {}
        k = hb.get('probe_seq')
        if k is None or hb.get('bound_lo_ns') is None or k in seen:
            continue
        seen.add(k)
        lo, hi = hb['bound_lo_ns'] / 1e6, hb['bound_hi_ns'] / 1e6
        out.append((k, r['t_mono'], hi, -lo, hb.get('chrony_worst_ns', 0) / 1e6 if hb.get('chrony_worst_ns') is not None else np.nan))
    return np.array(out, float)

def runs(bad):
    best = cur = 0; L = []
    for b in bad:
        if b:
            if cur: L.append(cur)
            cur = 0
        else:
            cur += 1; best = max(best, cur)
    if cur: L.append(cur)
    return best, L

for path in sys.argv[1:]:
    p = probes(path); name = path.split('/')[-2]
    seq, t, df, db, ch = p.T
    rtt = df + db; off = (df - db) / 2
    fast = rtt / 2 < 7.5
    worst = np.maximum(df, db)
    bad = np.maximum(worst, ch) > 20
    q = lambda v: 'p50 %6.1f p90 %6.1f p99 %6.1f' % tuple(np.percentile(v, [50, 90, 99]))
    print('== %s 프로브 %d, %.0f s, seq 누락 %d (간격 중앙 %.2f s)' % (name, len(p), t[-1] - t[0], int(seq[-1] - seq[0] + 1 - len(p)), np.median(np.diff(t))))
    print('  θ 추정(빠른 %d개 offset) 중앙 %.2f p5 %.2f p95 %.2f ms' % (fast.sum(), *np.percentile(off[fast], [50, 5, 95]))) if fast.sum() else None
    print('  df(Central→Edge) %s | >20 ms %.1f%%' % (q(df), 100 * np.mean(df > 20)))
    print('  db(Edge→Central) %s | >20 ms %.1f%%' % (q(db), 100 * np.mean(db > 20)))
    both = np.mean((df > 20) & (db > 20)); only_f = np.mean((df > 20) & (db <= 20)); only_b = np.mean((db > 20) & (df <= 20))
    print('  초과 구성: df만 %.1f%% db만 %.1f%% 둘 다 %.1f%% | 판정>20 %.1f%% | 상관계수(df,db) %.2f' % (100 * only_f, 100 * only_b, 100 * both, 100 * bad.mean(), np.corrcoef(df, db)[0, 1]))
    print('  가정: 한쪽이 항상 20 ms 안이면 남는 초과율 → df만 해결 %.1f%%, db만 해결 %.1f%% (현재 %.1f%%)' % (100 * np.mean(db > 20), 100 * np.mean(df > 20), 100 * bad.mean()))
    best, L = runs(bad); p_ok = 1 - bad.mean()
    n20 = sum(max(0, x - 19) for x in L)
    print('  연속 정상: 최장 %d, 20개 연속 시작 위치 %d곳 / %d | 독립 가정 %.5f vs 실제 비율 %.5f | 직전 초과 뒤 초과 %.1f%%, 직전 정상 뒤 초과 %.1f%%' % (
        best, n20, len(bad) - 19, p_ok ** 20, n20 / max(1, len(bad) - 19), 100 * np.mean(bad[1:][bad[:-1]]) if bad[:-1].any() else 0, 100 * np.mean(bad[1:][~bad[:-1]])))
    for th in (25, 30, 40):
        print('   (참고, 판정 변경 제안 아님) 두 편도 ≤%d ms 비율 %.1f%%' % (th, 100 * np.mean(np.maximum(df, db) <= th)))
