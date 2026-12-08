"""[12-01 후보 평가, 오프라인] 실차 net_status의 프로브 구간 [lo,hi]와 chrony 상한 B로 세 판정을 비교한다(읽기 전용, 어떤 코드에도 적용하지 않음).
S1(현행): max(|off|+반왕복, B) <= 20 ms — 프로브 하나로 증명.
S2(분리 후보): B <= 20 ms 이고, 프로브 구간이 [-B, +B]와 겹침(모순 없음). 왕복 지연은 시계 판정에 쓰지 않고 링크 상태로 따로 본다.
S3(절충): S2 + 최근 W s 안에 '반왕복 <= 20 - B'인 프로브(20 ms를 직접 증명한 표본)가 있음. (과거 표본을 쓰는 계열 — 11-29/30 불채택 부류, 비교용)
고장 주입(계산): 참 오프셋 E를 모든 프로브 구간에 더했을 때(chrony는 모름) 처음 막히기까지의 시간(S2는 첫 모순 프로브).
사용: s2_offline.py <net_status.jsonl>..."""
import json, sys
import numpy as np
def probes(path):
    seen, out = set(), []
    for line in open(path):
        if not line.startswith('{'): continue
        r = json.loads(line); cs = r['adapter'].get('clock_sync') or {}; hb = cs.get('hb') or {}
        k = hb.get('probe_seq')
        if k is None or k in seen or hb.get('bound_lo_ns') is None or hb.get('chrony_worst_ns') is None: continue
        seen.add(k); lo, hi = hb['bound_lo_ns'] / 1e6, hb['bound_hi_ns'] / 1e6
        out.append((r['t_mono'], lo, hi, hb['chrony_worst_ns'] / 1e6))
    return np.array(out)
def streak_share(ok, need=20):
    run = 0; good = 0
    for b in ok:
        run = run + 1 if b else 0; good += run >= need
    return good / max(len(ok), 1)
for path in sys.argv[1:]:
    P = probes(path)
    if not len(P): print(path.split('/')[-2], 'NO_PROBE'); continue
    t, lo, hi, B = P.T; off = (lo + hi) / 2; half = (hi - lo) / 2; worst = np.abs(off) + half
    s1 = np.maximum(worst, B) <= 20
    s2 = (B <= 20) & (lo <= B) & (hi >= -B)
    proof = half <= np.maximum(20 - B, 0)
    print('== %s probes %d, B max %.1f ms, 모순(S2) %d' % (path.split('/')[-2], len(P), B.max(), int((~((lo <= B) & (hi >= -B))).sum())))
    print('  통과율  S1 %.1f%% (10 s 연속 달성 구간 %.1f%%) | S2 %.1f%% (%.1f%%)' % (100 * s1.mean(), 100 * streak_share(s1), 100 * s2.mean(), 100 * streak_share(s2)))
    for W in (2, 5, 10):
        s3 = s2 & np.array([proof[(t <= ti) & (t > ti - W)].any() for ti in t])
        print('  S3 W=%2ds  통과 %.1f%% (10 s 연속 %.1f%%)' % (W, 100 * s3.mean(), 100 * streak_share(s3)))
    for E in (21, 25, 30, 50, 100):
        viol = (lo + E > B) | (hi + E < -B)
        s1b = np.maximum(np.abs(off + E) + half, B) > 20
        lat = []
        for i in range(len(t)):
            j = np.argmax(viol[i:]) if viol[i:].any() else None
            lat.append(t[i + j] - t[i] if j is not None else np.inf)
        lat = np.array(lat); fin = lat[np.isfinite(lat)]
        print('  시계 오차 +%3d ms: S1 즉시 차단 %.1f%% | S2 모순 프로브 %.1f%%, 차단까지 p50 %.1f p95 %.1f max %.1f s' % (E, 100 * s1b.mean(), 100 * viol.mean(), np.median(fin), np.percentile(fin, 95), fin.max()))
