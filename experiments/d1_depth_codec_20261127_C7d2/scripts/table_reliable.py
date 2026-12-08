#!/usr/bin/env python3
"""핵심 조건에서 Depth QoS·미들웨어 후보 비교표(구간 분리). 사용: table_reliable.py <vnet4 폴더>... > RELIABLE_COMPARE.md
후보: A 세트(run02, BestEffort KL2): fastrtps·cyclonedds·zenoh / E6(Reliable KL2): cyclonedds·fastrtps+mtu1400. 센서·제어 QoS 는 모든 후보 동일(센서 Reliable/BestEffort 원래 값, /ctrl Reliable KL10)."""
import json, statistics, sys
V4 = []
for d in sys.argv[1:]:
    for r in json.load(open(d + '/runs.json')):
        if r['ok'] and r['name'].startswith('E6'): r['dir'] = f"{d}/{r['name']}"; V4.append(r)
A = [a for a in json.load(open('results/vnet3_matrix_run02/runs.json')) if a['ok'] and a['set'] == 'A']
ag = lambda v, nd=1: '—' if not [x for x in v if x is not None] else f"{statistics.mean([x for x in v if x is not None]):.{nd}f}"
def cands(cond):
    out = []
    for rmw, lab in (('fastrtps', 'Fast DDS 기본 BE'), ('cyclonedds', 'Cyclone BE'), ('zenoh', 'Zenoh(TCP) BE')):
        out.append((lab, [json.load(open(f"results/vnet3_matrix_run02/{a['dir']}/metrics2.json")) for a in A if a['rmw'] == rmw and a['cond'] == cond]))
    for pat, lab in (('E6rel__cyclonedds', 'Cyclone Reliable'), ('E6rel__fastrtps_mtu1400', 'Fast DDS mtu1400 Reliable')):
        out.append((lab, [json.load(open(r['dir'] + '/metrics2.json')) for r in V4 if r['name'].startswith(pat) and r['name'].endswith('__' + cond)]))
    return out
print('| 조건 | 후보 | n | 구간 | Depth 손실 % | 사용가능 % | Depth Age p99 | Depth Age max | 폐기된 오래된 프레임 | 제어 Age p99 | 제어 Age max |')
print('|---|---|---|---|---|---|---|---|---|---|---|')
for cond in ('delay20_loss5', 'rate10m', 'outage2s', 'outage8s'):
    wins = ['OUTAGE', 'RECOVERY', 'POST'] if 'outage' in cond else ['STEADY']
    for lab, M in cands(cond):
        if not M: continue
        for w in wins:
            g = lambda tp, k, sub=None: [((x.get(k) or {}).get(sub) if sub else x.get(k)) for x in [m['topics'].get(tp, {}).get('windows', {}).get(w) for m in M] if x]
            print(f"| {cond} | {lab} | {len(M)} | {w} | {ag(g('/depth', 'loss_pct'))} | {ag(g('/depth', 'usable_pct'))} | {ag(g('/depth', 'age_ms', 'p99'))} | {ag(g('/depth', 'age_ms', 'max'))} | {ag(g('/depth', 'stale_discarded'), 0)} | {ag(g('/ctrl', 'age_ms', 'p99'))} | {ag(g('/ctrl', 'age_ms', 'max'))} |")
