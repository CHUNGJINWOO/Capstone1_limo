#!/usr/bin/env python3
"""Robust stop metrics for the fault runs: inject time -> last non-zero Gate output, last GT motion (v>0.02 or |w|>0.05), travelled distance after injection.
'still moving at end' means the GT never came to rest before the run window ended (the in-run 'first v<0.02' check can be fooled by a transient slow-down).
usage: fault_metrics.py <run>/office_r8_fleet_agent_kill [...]"""
import json, sys
for R in sys.argv[1:]:
    ev = [json.loads(l) for l in open(f'{R}/events.jsonl')]
    inj = next((e for e in ev if e['k'] == 'inject'), None)
    if not inj: print(R, 'no inject event'); continue
    t0 = inj['mono']
    go = [(e['mono'] - t0, e['v'], e['w']) for e in ev if e['k'] == 'gate_out' and e['mono'] >= t0]
    nzg = [x for x in go if abs(x[1]) > 1e-9 or abs(x[2]) > 1e-9]
    rows = [l.strip().split(',') for l in list(open(f'{R}/gt.csv'))[1:]]
    gt = [(float(r[1]) - t0, float(r[5]), float(r[6]), float(r[7])) for r in rows if float(r[1]) >= t0 - 0.2]
    end = gt[-1][0]; mv = [g for g in gt if g[0] >= 0 and (abs(g[1]) > 0.02 or abs(g[2]) > 0.05)]
    p0 = next((g[3] for g in gt if g[0] >= 0), None)
    still = bool(mv) and end - mv[-1][0] < 0.3
    print(json.dumps(dict(run=R.split('/')[0], inject=inj.get('detail'), window_s=round(end, 2), gate_last_nonzero_s=None if not nzg else round(nzg[-1][0], 3),
                          gate_zero_before_window_end=bool(not nzg or end - nzg[-1][0] > 0.3), gt_last_moving_s=None if not mv else round(mv[-1][0], 3), gt_still_moving_at_end=still,
                          travel_after_inject_m=None if not mv else round(mv[-1][3] - p0, 3))))
