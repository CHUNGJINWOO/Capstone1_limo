#!/usr/bin/env python3
"""시뮬 run 의 stack 로그만 읽어 Gate 최초 FAILSAFE 를 집계한다(읽기 전용).
기동 래치 = 최초 FAILSAFE(SIGINT 이전)가 감독기의 agent service_ready 이전(또는 기록 없음)인 경우. 그 뒤의 것은
시험 주입 구간과 섞이므로 기동 래치로 세지 않고 after_ready 로만 남긴다. 사용: analyze_startup_latch.py <offline_s0> <출력 json>"""
import json, re, sys
from pathlib import Path

base = Path(sys.argv[1]); rows = []
stamp = lambda line: float(m.group(1)) if (m := re.search(r'\[(\d{10}\.\d+)\] \[stall_detector_node\]', line)) else None
for run in sorted((base / 'runs').iterdir()):
    log = run / 'sup_logs/stack.0.log'
    if not log.exists():
        continue
    init = armed = fault = None; flags = None; state = None; sigint = False
    for line in log.read_text(errors='replace').splitlines():
        if 'user interrupted with ctrl-c' in line:
            sigint = True
        if 'StallDetectorNode initialized' in line:
            init = stamp(line)
        elif '[ARMED]' in line and armed is None:
            armed = stamp(line)
        elif '[FAIL-SAFE' in line and fault is None and not sigint:
            fault = stamp(line); m = re.findall(r'(\w+_stale|depth_fault)=(True|False)', line)
            flags = [k for k, v in m if v == 'True']
            state = re.search(r'\[(FAIL-SAFE[^\]]*)\]', line).group(1)
            if 'STARTUP' in line:
                flags = [line.split('not ready after')[-1][:200]]
    name, _, n = run.name.rpartition('_t')
    retried = bool(name) and n.isdigit() and (run.parent / f'{name}_t{int(n) + 1}').exists()
    meta = json.loads((run / 'meta.json').read_text()) if (run / 'meta.json').exists() else {}
    a = meta.get('args', {})
    ev = run / 'sup_logs/supervisor_events.jsonl'
    E = [json.loads(x) for x in ev.read_text().splitlines()] if ev.exists() else []
    at = lambda kind, svc: next((e['t'] for e in E if e['kind'] == kind and e.get('service') == svc), None)
    agent_start, agent_ready = at('service_start', 'agent'), at('service_ready', 'agent')
    startup = fault is not None and (agent_ready is None or fault < agent_ready)
    after_ready = fault is not None and not startup
    rows.append({'run': run.name, 'c2': a.get('nav2_c2'), 'allow_motor': a.get('allow_motor'), 'overlay': (a.get('agent_overlay') or '').split('/experiments/')[-1].split('/install')[0] or None,
                 'armed_after_s': armed and init and round(armed - init, 2), 'fault_after_armed_s': fault and armed and round(fault - armed, 2),
                 'retried': retried, 'startup_latch': startup, 'after_ready_fault': after_ready, 'state': state, 'flags': flags,
                 'fault_after_gate_init_s': fault and init and round(fault - init, 1), 'fault_after_agent_start_s': fault and agent_start and round(fault - agent_start, 1)})
s = [r for r in rows if r['startup_latch']]
from collections import Counter
out = {'runs': len(rows), 'startup_latch': len(s), 'retried_subset': sum(r['retried'] for r in s), 'after_ready_fault': sum(r['after_ready_fault'] for r in rows),
       'flag_combos': Counter(','.join(r['flags'] or []) for r in s).most_common(), 'rows': rows}
Path(sys.argv[2]).write_text(json.dumps(out, ensure_ascii=False, indent=1))
print(json.dumps({k: out[k] for k in ('runs', 'startup_latch', 'retried_subset', 'after_ready_fault', 'flag_combos')}, ensure_ascii=False))
for r in s:
    print(r['run'], r['retried'], r['fault_after_gate_init_s'], r['fault_after_agent_start_s'], r['flags'])
