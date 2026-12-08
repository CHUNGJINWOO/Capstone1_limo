"""[12-01] 학교 Wi-Fi 실측 지연을 가상망 netem 계획(D5_LINKPLAN)으로 바꾼다(읽기 전용).
loaded: 실차 Central 세션의 시계 프로브에서 편도 지연 복원 — 참 오프셋 ≈ 0(chrony 수 ms)이므로 Central→Edge ≈ 상한 hi, Edge→Central ≈ -lo.
idle  : ROS 없는 ping(왕복)의 절반을 양방향 같은 값으로.
한계: 편도 값에는 두 PC의 처리 대기와 시계 차(수 ms)가 섞여 있다. 0.5 s 간격으로 계단식 적용(그 사이 순간값은 모른다).
      netem 지연을 줄이는 순간 패킷 순서가 바뀔 수 있다(실무선 FIFO와 다름). 부하에 따라 지연이 변하는 효과는 재현하지 않는다(외생 지연).
사용: school_trace.py loaded <net_status.jsonl> <초> | idle <ping.txt> <초>   → 표준출력 계획, <출력>.json 요약"""
import json, re, sys
import numpy as np
mode, path, dur = sys.argv[1], sys.argv[2], float(sys.argv[3])
pairs = []
if mode == 'loaded':
    seen = set()
    for line in open(path):
        if not line.startswith('{'): continue
        r = json.loads(line); hb = (r['adapter'].get('clock_sync') or {}).get('hb') or {}
        k = hb.get('probe_seq')
        if k is None or k in seen or hb.get('bound_lo_ns') is None: continue
        seen.add(k); pairs.append((hb['bound_hi_ns'] / 1e6, -hb['bound_lo_ns'] / 1e6))
else:
    v = [(float(a), float(b)) for a, b in re.findall(r'\[([\d.]+)\].*?time=([\d.]+) ms', open(path).read())]
    t0, nxt = v[0][0], 0.0
    for t, rtt in v:
        if t - t0 >= nxt: pairs.append((rtt / 2, rtt / 2)); nxt += 0.5
n = int(dur / 0.5); base = len(pairs); pairs = [pairs[i % base] for i in range(n)]
clip = lambda x: min(max(x, 0.3), 700.0)
plan = []
for i, (c2e, e2c) in enumerate(pairs):
    t = 3.0 + 0.5 * i
    plan.append('%.1f:netem_c delay %.1fms' % (t, clip(c2e))); plan.append('%.1f:netem_e delay %.1fms' % (t, clip(e2c)))
a = np.array([[clip(x), clip(y)] for x, y in pairs])
sys.stderr.write(json.dumps({'mode': mode, 'source_samples': base, 'steps': n, 'c2e_ms': [round(float(np.percentile(a[:, 0], p)), 1) for p in (50, 90, 99)], 'e2c_ms': [round(float(np.percentile(a[:, 1], p)), 1) for p in (50, 90, 99)], 'over20_c2e': round(float((a[:, 0] > 20).mean()), 3), 'over20_e2c': round(float((a[:, 1] > 20).mean()), 3), 'rtt_over40': round(float((a.sum(1) > 40).mean()), 3)}) + '\n')
print(';'.join(plan), end='')
