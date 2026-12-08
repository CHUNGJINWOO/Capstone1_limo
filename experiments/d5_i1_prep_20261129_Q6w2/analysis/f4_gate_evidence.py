#!/usr/bin/env python3
"""f4의 기존 격리망 실행 기록에서 Safety Gate not_ready·게이트 상태 계약 근거를 뽑는다(읽기만, 새 시험 아님).

사용: f4_gate_evidence.py <M3t7 runs 폴더>
- 입력: <run>/net_status.jsonl(central_net이 Edge에서 받은 안전 상태), <run>/driver_topics.jsonl(실제 f4 게이트의 상태 토픽), events.txt(장애 주입)
- 정상 구간: 필수 증거가 처음 모두 OK가 된 때부터 첫 제어 사건(events.txt) 전까지. 사건이 없으면 끝까지.
- 한계: 상태 표본(약 0.2 s)이며, 대부분의 실행은 arm 전후의 짧은 구간만 정상이다. 웹 패치를 얹은 게이트의 기록이 아니다.
"""
import json
import sys
from collections import Counter
from pathlib import Path

runs = sorted(p for p in Path(sys.argv[1]).glob('f4*') if (p / 'driver_topics.jsonl').is_file())
total = Counter(); sizes = []; gaps = []; rows = []; not_ready_values = Counter(); keys = Counter()
for run in runs:
    events = []
    if (run / 'events.txt').is_file():
        events = [float(l.split(' ', 1)[0]) for l in (run / 'events.txt').read_text().splitlines() if l.strip()]
    first_event = min(events) if events else None
    gate, armed_at = [], None
    for line in open(run / 'driver_topics.jsonl'):
        r = json.loads(line)
        if r['topic'] == 'gate':
            gate.append((r['t'], r['data']))
        elif r['topic'] == 'event' and r['data'].get('type') == 'armed' and armed_at is None:
            armed_at = r['t']
    if not gate:
        continue
    prev = None; first_ok = None; normal = Counter(); stall = 0; blocked = Counter()
    for t, d in gate:
        sizes.append(len(json.dumps(d, ensure_ascii=False).encode()))
        if prev is not None:
            gaps.append(t - prev)
        prev = t
        keys.update(d.keys())
        sp = d.get('safety_profile') or {}
        ev = sp.get('evidence') or {}
        code = ev.get('safety', 'NO_EVIDENCE')
        if 'STALL_PENDING' in code:
            stall += 1
        if code.startswith('EDGE_SAFETY_NOT_READY') or code == 'EDGE_SAFETY_CONTRACT_INCOMPLETE':
            blocked[code] += 1
        all_ok = bool(sp.get('required')) and all(ev.get(n) == 'OK' for n in sp['required'])
        if all_ok and first_ok is None:
            first_ok = t
        if first_ok is not None and (first_event is None or t < first_event) and t >= first_ok:
            normal['OK' if all_ok else code if code != 'OK' else 'OTHER:' + ','.join(n for n in sp.get('required', []) if ev.get(n) != 'OK')] += 1
    nr_first_empty = None; nr_start = None; nr_in = Counter()
    if (run / 'net_status.jsonl').is_file():
        for line in open(run / 'net_status.jsonl'):
            r = json.loads(line)
            s = r.get('safety')
            if not isinstance(s, dict):
                continue
            if nr_start is None:
                nr_start = r.get('t_mono')
            v = s.get('not_ready')
            key = json.dumps(v)
            not_ready_values[(key, s.get('state'))] += 1
            if v == [] and nr_first_empty is None:
                nr_first_empty = r.get('t_mono')
    rows.append({'run': run.name, 'armed': armed_at is not None, 'first_all_ok_s': None if first_ok is None else round(first_ok - gate[0][0], 1),
                 'not_ready_empty_after_s': None if nr_first_empty is None or nr_start is None else round(nr_first_empty - nr_start, 1),
                 'normal_samples': sum(normal.values()), 'normal_not_ok': {k: v for k, v in normal.items() if k != 'OK'},
                 'safety_not_ready_codes': dict(blocked), 'stall_pending_samples': stall, 'events': len(events)})
print('runs', len(rows), '| armed', sum(r['armed'] for r in rows), '| first_all_ok 관측', sum(r['first_all_ok_s'] is not None for r in rows))
empty = [r['not_ready_empty_after_s'] for r in rows if r['not_ready_empty_after_s'] is not None]
print('not_ready가 빈 목록이 된 실행', len(empty), '/', len(rows), '| 첫 안전 상태 수신부터[s] min/median/max',
      (min(empty), sorted(empty)[len(empty) // 2], max(empty)) if empty else None)
print('정상 구간 표본', sum(r['normal_samples'] for r in rows), '| 그중 OK 아님', sum(sum(r['normal_not_ok'].values()) for r in rows))
for r in rows:
    if r['normal_not_ok']:
        print('  정상 구간 OK 아님', r['run'], r['normal_not_ok'])
print('안전 증거 NOT_READY·계약 불완전 코드(전체 구간):')
agg = Counter()
for r in rows:
    agg.update(r['safety_not_ready_codes'])
print(' ', dict(agg))
print('STALL_PENDING 표본이 있는 실행:', {r['run']: r['stall_pending_samples'] for r in rows if r['stall_pending_samples']})
print('(net_status) not_ready 값 × Gate 상태:')
for (v, st), c in sorted(not_ready_values.items(), key=lambda kv: -kv[1])[:20]:
    print(' ', c, st, v)
s = sorted(sizes); g = sorted(gaps)
print('게이트 상태 메시지 바이트(JSON) median/p99/max', s[len(s) // 2], s[int(len(s) * .99)], s[-1], '| 표본', len(s))
print('수신 간격[s] median/p99/max', round(g[len(g) // 2], 3), round(g[int(len(g) * .99)], 3), round(g[-1], 3))
print('상태 키:', sorted(keys))
json.dump(rows, sys.stdout if False else open(Path(__file__).with_name('f4_gate_evidence_rows.json'), 'w'), ensure_ascii=False, indent=1)
