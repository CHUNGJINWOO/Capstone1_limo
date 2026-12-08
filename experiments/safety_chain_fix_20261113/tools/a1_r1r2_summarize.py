#!/usr/bin/env python3
"""a1_r1r2_summarize.py - aggregate runs/<run_id>/summary.json of tools/a1_r1r2_live_test.py.
For every scenario: the outcome PREDICTED from the disassembled Humble rules (approach pre-check points >= max_points(1), StopZone points > 1, crossing rule
with float32 footprint vertices for the topic polygon, float64 yaml vertices for StopZone) vs the OBSERVED monitor/robot behaviour, per variant and rep.
A prediction mismatch is reported as FAIL (the prediction, not the safety behaviour, is what is being tested). Unexpected = never turned into PASS.
For fixed3 runs it also checks A1 (memory_block_points) against the observed monitor action.
usage: python3 tools/a1_r1r2_summarize.py <run_id>"""
import json, os, sys
WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); run = sys.argv[1]; S = json.load(open(os.path.join(WS, 'runs', run, 'summary.json')))
PRED = {}
for n in ('N0', 'N1', 'N2'):
    for fp in ('fpON', 'fpOFF'):
        for c in ('fwd', 'rot'):
            k = int(n[1]); PRED[f'R1_{n}_{fp}_{c}'] = dict(blocked=(k >= 1) if fp == 'fpON' else (k > 1), points=k)
PRED.update({'E_rear_edge_fpON': dict(blocked=True), 'E_rear_out_fpON': dict(blocked=False), 'E_bottom_edge_fpON': dict(blocked=True), 'E_top_edge_fpON': dict(blocked=False),
             'E_front2_edge_fpOFF': dict(blocked=True), 'E_front2_out_fpOFF': dict(blocked=False),
             'R2_control': dict(contact=False), 'R2a_points_miswired': dict(contact=True), 'R2b_points_cut_at_4p5s': dict(contact=True)})
# optional 2nd argument 'humble': edge predictions from the DISASSEMBLED Humble 1.1.20 Polygon::getPointsInside rule
# ((p.y <= y_i) == (p.y > y_j) and x_inter > p.x, float32 topic vertices), stated before the follow-up run; default = pre-registered node crossing rule
if len(sys.argv) > 2 and sys.argv[2] == 'humble':
    PRED.update({'E_rear_edge_fpON': dict(blocked=True), 'E_rear_out_fpON': dict(blocked=False), 'E_bottom_edge_fpON': dict(blocked=False), 'E_bottom_in_fpON': dict(blocked=True),
                 'E_top_edge_fpON': dict(blocked=True), 'E_top_out_fpON': dict(blocked=False)})
PRED.setdefault('E_bottom_in_fpON', dict(blocked=True)); PRED.setdefault('E_top_out_fpON', dict(blocked=False))
rows = {}; tot = dict(PASS=0, FAIL=0, INVALID=0)
for key, r in sorted(S.items()):
    variant, rest = key.split('/', 1); name, rep = rest.rsplit('_rep', 1); p = PRED[name]; chk = {}
    if 'blocked' in p: chk['blocked'] = (r['blocked'] == p['blocked'], r['blocked'])
    if 'contact' in p: chk['contact'] = (r['contact_or_overrun'] == p['contact'], r['contact_or_overrun'])
    if 'points' in p:
        mi = r['pre_cmd_window']['memory_points_inside']; chk['points_inside_pre'] = (mi['min'] == mi['max'] == p['points'], [mi['min'], mi['max']])
    a1 = r['pre_cmd_window']['a1']
    if variant == 'fixed3' and name.startswith('R1_') and a1:
        fpon = '_fpON_' in name; met = a1['approach_met'] if fpon else a1['stopzone_met']
        chk['a1_rule_field_matches_monitor'] = (met == [r['blocked']], met)
        chk['a1_points_equal_received'] = (a1['points_in_fp'] == [p['points']], a1['points_in_fp'])
    valid, why = True, ''                                              # a test whose stimulus did not happen is INVALID, never PASS/FAIL
    hl = os.path.join(WS, 'runs', run, variant, f'{name}_rep{rep}', 'helper.jsonl')
    if name.startswith('E_'):
        mi = r['pre_cmd_window']['memory_points_inside']; started = os.path.exists(hl) and '"start"' in open(hl).read()
        if not started or not mi['n_msgs'] or (('_fpON' in name) and r['approach_footprint_msgs'] == 0): valid, why = False, f'injector not running (started={started}, memory msgs={mi["n_msgs"]}, footprint msgs={r["approach_footprint_msgs"]})'
    if name.startswith('R2b'):
        if not (os.path.exists(hl) and '"cut"' in open(hl).read()): valid, why = False, 'relay cut not logged'
    ok = all(v[0] for v in chk.values()); tot[('PASS' if ok else 'FAIL') if valid else 'INVALID'] = tot.get(('PASS' if ok else 'FAIL') if valid else 'INVALID', 0) + 1
    rows.setdefault(name, {}).setdefault(variant, []).append(dict(rep=int(rep), ok=ok, valid=valid, invalid_reason=why, checks={k: v[1] for k, v in chk.items()}, failed=[k for k, v in chk.items() if not v[0]],
                                                                   moved=r['robot_moved'], min_gap=r['min_gap_m'], mon_nonzero=r['monitor_out_nonzero_cmd_phase'], gate_nonnormal=r['gate_nonnormal_after_cmd'],
                                                                   fp_msgs=r['approach_footprint_msgs']))
out = dict(run_id=run, totals=tot, predictions=PRED, scenarios=rows)
json.dump(out, open(os.path.join(WS, 'runs', run, 'verdict.json'), 'w'), indent=1)
print('totals', tot)
for name, by in rows.items():
    line = []
    for v, L in sorted(by.items()):
        line.append(f"{v}: " + ' '.join(('INVALID' if not x['valid'] else 'P' if x['ok'] else 'F') + f"(mv {x['moved']}, gap {x['min_gap']}{', ' + ','.join(x['failed']) if x['failed'] else ''})" for x in sorted(L, key=lambda x: x['rep'])))
    print(f"{name:26s} pred={PRED[name]} | " + ' | '.join(line))
