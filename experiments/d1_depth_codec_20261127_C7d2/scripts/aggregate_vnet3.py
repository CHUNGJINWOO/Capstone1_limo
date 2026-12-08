#!/usr/bin/env python3
"""vnet3 행렬 결과(runs.json)를 집계해 한국어 표(markdown)로 출력. 사용: aggregate_vnet3.py <행렬 폴더> > SUMMARY.md
각 칸은 성공 실행의 평균±표준편차(반복 수 n). 실패 실행 수·무결성 실패 수를 맨 앞에 적는다."""
import json, statistics, sys, collections
R = sys.argv[1]; runs = json.load(open(R + '/runs.json'))
def agg(v, nd=1):
    v = [x for x in v if x is not None]
    if not v: return '—'
    return f'{statistics.mean(v):.{nd}f}' + (f'±{statistics.stdev(v):.{nd}f}' if len(v) > 1 else '')
fails = [r for r in runs if not r['ok']]
integ = sum((r['metrics'].get('topics', {}).get('/depth', {}) or {}).get('content_or_integrity_fail', 0) for r in runs if r['ok'])
print(f'실행 {len(runs)}회, 실패 {len(fails)}회, Depth 무결성 실패(SHA-1 불일치·복원 오류) 합계 {integ}건.\n')
RM = ['fastrtps', 'fastrtps_tuned', 'cyclonedds', 'zenoh']
def cell(s, depth, rmw, cond): return [r for r in runs if r['ok'] and r['set'] == s and r['rmw'] == rmw and r['cond'] == cond]
SETS = collections.OrderedDict()
for r in runs: SETS.setdefault((r['set'], r['depth']), [])
for r in runs:
    if r['cond'] not in SETS[(r['set'], r['depth'])]: SETS[(r['set'], r['depth'])].append(r['cond'])
for (s, depth), conds in SETS.items():
    print(f'### 세트 {s} — Depth = {depth}\n')
    print('| 조건 | RMW | n | 토픽 | 손실 % | Age p50 | p95 | p99 | max (ms) | 예산 초과 표본 | 지터 p99 ms | 최대 간격 ms | 무결성 실패 |')
    print('|---|---|---|---|---|---|---|---|---|---|---|---|---|')
    for cond in conds:
        for rmw in RM:
            rs = cell(s, depth, rmw, cond)
            if not rs: continue
            for tp in (['/depth'] if depth != 'none' else []) + ['/odom', '/scan', '/imu', '/ctrl']:
                T = [r['metrics']['topics'][tp] for r in rs if tp in r['metrics']['topics']]
                if not T: continue
                print(f"| {cond} | {rmw} | {len(T)} | {tp} | {agg([t['loss_pct'] for t in T])} | {agg([t['age_ms']['p50'] for t in T])} | {agg([t['age_ms']['p95'] for t in T])} | {agg([t['age_ms']['p99'] for t in T])} | {agg([t['age_ms']['max'] for t in T])} | {agg([t['stale_over_budget'] for t in T], 0)} | {agg([t['jitter_ms']['p99'] for t in T], 2)} | {agg([t['max_gap_ms'] for t in T], 0)} | {sum(t['content_or_integrity_fail'] for t in T)} |")
    print()
    print('자원·대역·단절 복구\n')
    print('| 조건 | RMW | Edge→Central kbit/s | Central→Edge kbit/s | CPU Edge/Central/라우터 % | RSS Edge/Central/라우터 MB | Central Depth 복원 ms p50 | 단절: 첫 신선 depth/odom/ctrl ms | 3연속 신선 depth/odom/ctrl ms | 오래된 백로그 depth/odom/ctrl | **재무장 전달 준비 ms** |')
    print('|---|---|---|---|---|---|---|---|---|---|---|')
    for cond in conds:
        for rmw in RM:
            rs = cell(s, depth, rmw, cond)
            if not rs: continue
            M = [r['metrics'] for r in rs]; res = lambda n, k: agg([m['resources'].get(n, {}).get(k) for m in M])
            def out(tp, k): return agg([(m['topics'].get(tp, {}).get('outage') or {}).get(k) for m in M], 0)
            outage = 'outage' in cond
            print(f"| {cond} | {rmw} | {agg([m['bandwidth'].get('edge_to_central_kbit_s') for m in M], 0)} | {agg([m['bandwidth'].get('central_to_edge_kbit_s') for m in M], 0)} | {res('edge', 'cpu_mean')}/{res('central', 'cpu_mean')}/{res('zenohd', 'cpu_mean')} | {res('edge', 'rss_max_mb')}/{res('central', 'rss_max_mb')}/{res('zenohd', 'rss_max_mb')} | {agg([m.get('central_depth_decode_ms_p50') for m in M], 2)} | "
                  + (f"{out('/depth', 'first_fresh_ms')}/{out('/odom', 'first_fresh_ms')}/{out('/ctrl', 'first_fresh_ms')} | {out('/depth', 'three_fresh_ms')}/{out('/odom', 'three_fresh_ms')}/{out('/ctrl', 'three_fresh_ms')} | {out('/depth', 'backlog_stale_after_up')}/{out('/odom', 'backlog_stale_after_up')}/{out('/ctrl', 'backlog_stale_after_up')} | {agg([m.get('rearm_delivery_ready_ms') for m in M], 0)} |" if outage else "— | — | — | — |"))
    print()
if fails:
    print('### 실패 실행(보존)\n'); [print('-', r['dir'], r['metrics'].get('error')) for r in fails]
