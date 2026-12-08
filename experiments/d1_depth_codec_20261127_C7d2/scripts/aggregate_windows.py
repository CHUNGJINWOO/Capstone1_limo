#!/usr/bin/env python3
"""run02(metrics2.json) 집계: 단절 구간 손실과 복구 후 정상 상태 손실을 분리한 표. 사용: aggregate_windows.py <행렬 폴더> <세트(A|B|C|D)>"""
import json, statistics, sys
R, S = sys.argv[1], sys.argv[2]; runs = json.load(open(R + '/runs.json')); RM = ['fastrtps', 'fastrtps_tuned', 'cyclonedds', 'zenoh']
def agg(v, nd=1):
    v = [x for x in v if x is not None]
    return '—' if not v else f'{statistics.mean(v):.{nd}f}' + (f'±{statistics.stdev(v):.{nd}f}' if len(v) > 1 else '')
def load(r): return json.load(open(f"{R}/{r['dir']}/metrics2.json"))
conds = []
for r in runs:
    if r['set'] == S and r['cond'] not in conds: conds.append(r['cond'])
print(f'### 세트 {S} — Depth 구간별(손실%·사용가능%·Age p99/max ms) 평균±표준편차\n')
print('| 조건 | RMW | n | 구간 | 손실 % | 사용가능 % (수신−오래된) | Depth Age p99 | Depth Age max | 폐기된 오래된 프레임 | 제어(/ctrl) Age p99 | 제어 Age max | 제어 손실 % |')
print('|---|---|---|---|---|---|---|---|---|---|---|---|')
for cond in conds:
    for rmw in RM:
        rs = [r for r in runs if r['ok'] and r['set'] == S and r['rmw'] == rmw and r['cond'] == cond]
        if not rs: continue
        M = [load(r) for r in rs]; wins = ['PRE', 'OUTAGE', 'RECOVERY', 'POST'] if 'outage' in cond else ['STEADY']
        for w in wins:
            def g(tp, key, sub=None):
                out = []
                for m in M:
                    x = m['topics'].get(tp, {}).get('windows', {}).get(w)
                    if x is None: continue
                    v = x[key] if sub is None else (x[key] or {}).get(sub)
                    out.append(v)
                return out
            print(f"| {cond} | {rmw} | {len(M)} | {w} | {agg(g('/depth', 'loss_pct'))} | {agg(g('/depth', 'usable_pct'))} | {agg(g('/depth', 'age_ms', 'p99'))} | {agg(g('/depth', 'age_ms', 'max'))} | {agg(g('/depth', 'stale_discarded'), 0)} | {agg(g('/ctrl', 'age_ms', 'p99'))} | {agg(g('/ctrl', 'age_ms', 'max'))} | {agg(g('/ctrl', 'loss_pct'))} |")
