"""Analyse gate_trace.py output (+ repro marks). usage: analyse_gate_stall.py <run_dir> [--gap-ms 100] > summary.json"""
import json, sys
from pathlib import Path

run = Path(sys.argv[1]); TD = Path(sys.argv[sys.argv.index('--trace-dir') + 1]) if '--trace-dir' in sys.argv else run / 'gate_trace'; GAP = float(sys.argv[sys.argv.index('--gap-ms') + 1]) if '--gap-ms' in sys.argv else 100.0
tr = [json.loads(l) for l in (TD / 'trace.jsonl').read_text().splitlines() if l.strip()]
pr = [json.loads(l) for l in (TD / 'probe.jsonl').read_text().splitlines() if l.strip()]
marks = [json.loads(l) for l in (run / 'marks.jsonl').read_text().splitlines()] if (run / 'marks.jsonl').exists() else []
ctrl = [e for e in tr if e['k'] == 'timer:start' and e['n'].startswith('control_loop')]
scans = [e for e in tr if e['k'] == 'sub:start' and e['n'] == '/scan']
status = [e for e in tr if e['k'] == 'pub' and e['n'] == '/stall_detector/status_json']
out_pub = [e for e in tr if e['k'] == 'pub' and e['n'] == '/cmd_vel']


def nearest_mark(m):
    prev = [k for k in marks if k['m'] <= m]
    return (prev[-1]['k'], round((m - prev[-1]['m']) / 1e9, 2)) if prev else None


def running_at(t0, t1):
    """Callbacks that started before t1 and ended after t0 (or never ended) — i.e. occupied the executor across the gap."""
    open_ = {}
    res = []
    for e in tr:
        if e['m'] > t1: break
        key = (e['k'].split(':')[0], e['n'])
        if e['k'].endswith(':start'): open_[key] = e['m']
        elif e['k'].endswith(':end') and key in open_:
            s = open_.pop(key)
            if e['m'] > t0 and s < t1 and (e['m'] - s) / 1e6 >= 20: res.append({'cb': f'{key[0]}:{key[1]}', 'ms': round((e['m'] - s) / 1e6, 1)})
    res += [{'cb': f'{k[0]}:{k[1]}', 'ms': None, 'note': 'not ended in window'} for k, s in open_.items() if s < t1 and t1 - s > 20e6]
    return res


wit = [json.loads(l) for l in (run / 'witness.jsonl').read_text().splitlines() if l.strip()] if (run / 'witness.jsonl').exists() else []
w_scan = [w for w in wit if w['k'] == 'scan']; w_stat = [w for w in wit if w['k'] == 'status']


def witness_view(t0, t1):
    """Outside view of the same window: scans the independent receiver got (delivery on time?) and Gate status it saw."""
    ws = [w for w in w_scan if t0 < w['m'] < t1]; prev = [w for w in w_scan if w['m'] <= t0][-1:]
    nxt = [w for w in w_scan if w['m'] >= t1][:1]
    return {'witness_scans_in_gap': len(ws), 'witness_status_in_gap': len([w for w in w_stat if t0 < w['m'] < t1]),
            'witness_max_scan_gap_ms': round(max([(b['m'] - a['m']) / 1e6 for a, b in zip(prev + ws, ws + nxt)] or [0]), 1) if wit else None}


gaps = []
for a, b in zip(ctrl, ctrl[1:]):
    d = (b['m'] - a['m']) / 1e6
    if d >= GAP:
        ps = [p for p in pr if a['m'] <= p['m'] <= b['m'] + 60e6]
        sc_after = [s for s in scans if b['m'] <= s['m'] <= b['m'] + 300e6]
        sc_in = [s for s in scans if a['m'] < s['m'] < b['m']]
        prev_scan = [s for s in scans if s['m'] <= a['m']][-1:]
        gaps.append({'t_wall': a['w'], 'control_gap_ms': round(d, 1), 'nearest_trigger': nearest_mark(a['m']),
                     'callbacks_in_gap': running_at(a['m'], b['m']),
                     'probe_overshoot_max_ms': max([p['overshoot_max_ms'] for p in ps] or [None], key=lambda v: v or 0),
                     'probe_run_delay_max_thread_ms': max([p['run_delay_ms_max_thread'] for p in ps] or [None], key=lambda v: v or 0),
                     'probe_ctx_invol': sum(p['ctx_invol'] for p in ps), 'probe_rows': len(ps),
                     'scans_received_in_gap': len(sc_in), **witness_view(a['m'], b['m']),
                     'scans_after_gap_stamp_age_s': [round(s['w'] - s['x'], 3) for s in sc_after if s.get('x')][:5],
                     'scan_gap_s': round((sc_after[0]['m'] - prev_scan[0]['m']) / 1e9, 3) if sc_after and prev_scan else None})
lat = [round(s['w'] - s['x'], 4) for s in scans if s.get('x')]
st_gaps = [round((b['m'] - a['m']) / 1e6, 1) for a, b in zip(status, status[1:]) if (b['m'] - a['m']) / 1e6 >= 250]
states = []
for e in status:
    st = (e.get('x') or [None])[0]
    if not states or states[-1][1] != st: states.append((e['w'], st, (e.get('x') or [None, None])[1]))
print(json.dumps({'run': str(run), 'control_ticks': len(ctrl), 'scans': len(scans),
                  'scan_latency_s': {'p50': sorted(lat)[len(lat) // 2] if lat else None, 'max': max(lat) if lat else None},
                  'control_gaps': gaps, 'status_gaps_ms_ge_250': st_gaps,
                  'gate_state_changes': [(round(t, 2), s, r) for t, s, r in states][:20],
                  'probe_overshoot_p99_ms': sorted(p['overshoot_max_ms'] for p in pr)[int(len(pr) * .99)] if pr else None,
                  'marks': len(marks)}, indent=1, default=str))
