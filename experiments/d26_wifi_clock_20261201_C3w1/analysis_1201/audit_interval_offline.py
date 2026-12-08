"""감사 §6.1 식(구간에 drift만 더해 교집합, 벽-raw 조정 추적 없음)을 실차 net_status의 프로브 구간에 적용(읽기 전용, 비교용).
한계: net_status에는 raw 시각이 없어 d26 IntervalDriftMonitor(조정 추적판)는 이 기록으로 재현할 수 없다. 래치 대신 공집합 횟수를 센다."""
import json, sys
import numpy as np
for path in sys.argv[1:]:
    seen, P = set(), []
    for line in open(path):
        if not line.startswith('{'): continue
        r = json.loads(line); hb = (r['adapter'].get('clock_sync') or {}).get('hb') or {}
        k = hb.get('probe_seq')
        if k is None or k in seen or hb.get('bound_lo_ns') is None or hb.get('chrony_worst_ns') is None: continue
        seen.add(k); P.append((r['t_mono'], hb['bound_lo_ns'] / 1e6, hb['bound_hi_ns'] / 1e6, hb['chrony_worst_ns'] / 1e6))
    t, lo, hi, B = np.array(P).T
    for W in (4, 15):
        ok, empty, run, streak = [], 0, 0, 0
        for i in range(len(t)):
            sel = (t <= t[i]) & (t > t[i] - W); d = (t[i] - t[sel]) * 0.1
            L, H = np.max(lo[sel] - d), np.min(hi[sel] + d)
            if L > H: empty += 1; good = False
            else: good = max(abs(L), abs(H)) <= 20 and B[i] <= 20
            ok.append(good); run = run + 1 if good else 0; streak += run >= 20
        s1 = np.maximum(np.abs((lo + hi) / 2) + (hi - lo) / 2, B) <= 20
        print('%s W=%2ds: 통과 %.1f%% (latest %.1f%%), 10 s 연속 구간 %.1f%%, 공집합 %d/%d' % (path.split('/')[-2], W, 100 * np.mean(ok), 100 * s1.mean(), 100 * streak / len(ok), empty, len(t)))
