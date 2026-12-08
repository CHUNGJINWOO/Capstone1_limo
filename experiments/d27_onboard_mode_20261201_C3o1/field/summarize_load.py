#!/usr/bin/env python3
"""부하 시험 samples.jsonl을 묶음별로 요약한다(읽기 전용). 사용: summarize_load.py <samples.jsonl>"""
import json
import statistics as st
import sys

rows = [json.loads(x) for x in open(sys.argv[1])]
out = {}
for g in ('sensors', 'slam', 'ekf', 'navdepth'):
    s = [r for r in rows if r.get('event') == 's' and r['group'] == g]
    if not s:
        continue
    warm = [r for r in s if r['el'] >= 45] or s           # 기동 직후 45초는 율 계산에서 뺀다
    cpu = [r['cpu']['cpu'] for r in warm]
    core = [max(v for k, v in r['cpu'].items() if k != 'cpu') for r in warm]
    temp = [r['temps'].get('x86_pkg_temp') for r in s]
    rates = {}
    for t in sorted({k for r in warm for k in r['rates']}):
        v = [r['rates'].get(t, 0) for r in warm]
        rates[t] = [round(st.mean(v), 1), min(v)]
    procs = {}
    for r in warm:
        for k, (c, m) in r['proc_cpu_rss'].items():
            procs.setdefault(k, []).append((c, m))
    top = sorted(((round(st.mean(c for c, _ in v), 1), max(m for _, m in v), k) for k, v in procs.items()), reverse=True)[:5]
    out[g] = {'n': len(s), 'cpu_all_mean_max': [round(st.mean(cpu), 1), max(cpu)], 'busiest_core_mean': round(st.mean(core), 1),
              'temp_median_max': [st.median(temp), max(temp)], 'load_max': round(max(r['load'] for r in s), 2),
              'mem_avail_min_mb': min(r['mem_avail_mb'] for r in s), 'throttle_max': max(r['throttle'] for r in s),
              'cmd_vel_publishers_max': max(r['cmd_vel_publishers'] for r in s), 'rates_mean_min': rates, 'top_proc_cpu%_rssMB': top}
# [v2] 코어별 평균·최고, 토픽별 최악 나이·수신 간격, 경로 계획 결과
for g in list(out):
    s = [r for r in rows if r.get('event') == 's' and r['group'] == g]
    warm = [r for r in s if r['el'] >= 45] or s
    keys = sorted((k for k in warm[0]['cpu'] if k != 'cpu'), key=lambda k: int(k[3:]))
    out[g]['per_core_mean_max'] = {k: [round(st.mean(r['cpu'][k] for r in warm), 1), max(r['cpu'][k] for r in warm)] for k in keys}
    w = {}
    for r in warm:
        for t, (age, gap) in r.get('worst_age_gap_ms', {}).items():
            w.setdefault(t, ([], []))
            if age is not None:
                w[t][0].append(age)
            w[t][1].append(gap)
    q = lambda v: None if not v else [round(sorted(v)[len(v) // 2], 1), round(sorted(v)[int(len(v) * 0.99)], 1), round(max(v), 1)]
    out[g]['per_second_worst_ms_p50_p99_max'] = {t: {'age': q(v[0]), 'gap': q(v[1])} for t, v in w.items()}
    out[g]['mem_avail_first_last_mb'] = [s[0]['mem_avail_mb'], s[-1]['mem_avail_mb']]
plans = [r for r in rows if r.get('event') == 'plan']
ok = [r for r in plans if r.get('status') == 4]
if plans:
    pm = sorted(r['planning_ms'] for r in ok)
    rt = sorted(r['roundtrip_ms'] for r in ok)
    out['planner_probe'] = {'requests_logged': len(plans), 'succeeded': len(ok),
                            'other': sorted({str(r.get('result') or r.get('status')) for r in plans if r.get('status') != 4}),
                            'planning_ms_p50_max': [pm[len(pm) // 2], pm[-1]] if pm else None,
                            'roundtrip_ms_p50_max': [rt[len(rt) // 2], rt[-1]] if rt else None}
print(json.dumps(out, ensure_ascii=False, indent=1))
print([r for r in rows if r.get('event') in ('end', 'node_died', 'stopping')])
