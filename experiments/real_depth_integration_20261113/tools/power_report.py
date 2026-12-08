#!/usr/bin/env python3
"""Summarize a power_logger.py .jsonl after a power cut or a soak test (no ROS needed).

Usage: python3 power_report.py <file.jsonl>
Prints: time span, last record (this is the last second before the cut), voltage per minute, min/max, the largest
one-second voltage drops, Gate/depth state changes, temperature range, and gaps in the log (a gap = logger or system stall).
"""
import json
import statistics as st
import sys
import datetime


def main():
    rows = []
    for line in open(sys.argv[1]):
        try:
            rows.append(json.loads(line))
        except Exception:
            continue      # a half-written last line after a power cut is expected
    if not rows:
        print('no rows')
        return
    f = lambda t: datetime.datetime.fromtimestamp(t).strftime('%H:%M:%S')
    print(f'rows {len(rows)}  {f(rows[0]["wall"])} .. {f(rows[-1]["wall"])}  ({rows[-1]["wall"] - rows[0]["wall"]:.0f} s)')
    last = rows[-1]
    print('LAST RECORD:', json.dumps({k: last.get(k) for k in ('battery_v', 'limo_age_s', 'gate', 'depth_status', 'load', 'temps_c')}, ensure_ascii=False)[:420])
    v = [(r['wall'], r['battery_v']) for r in rows if isinstance(r.get('battery_v'), (int, float))]
    if v:
        t0 = v[0][0]
        per = {}
        for t, x in v:
            per.setdefault(int((t - t0) // 60), []).append(x)
        print('battery V  first %.2f  last %.2f  min %.2f  max %.2f' % (v[0][1], v[-1][1], min(x for _, x in v), max(x for _, x in v)))
        print('per-minute mean:', [(m, round(st.mean(xs), 2)) for m, xs in sorted(per.items())][-15:])
        drops = sorted(((b[1] - a[1], b[0]) for a, b in zip(v, v[1:])), key=lambda z: z[0])[:3]
        print('largest 1-sample voltage drops:', [(round(d, 2), f(t)) for d, t in drops])
    gaps = [(b['wall'] - a['wall'], a['wall']) for a, b in zip(rows, rows[1:]) if b['wall'] - a['wall'] > 2.5]
    print('log gaps > 2.5 s (system/logger stall):', [(round(g, 1), f(t)) for g, t in gaps[:8]] or 'none')
    prev = None
    ch = []
    for r in rows:
        g = (r.get('gate') or {}).get('state'), (r.get('depth_status') or {}).get('code')
        if g != prev:
            ch.append((f(r['wall']), g))
            prev = g
    print('gate/depth state changes:', ch[-12:])
    temps = [max(r['temps_c'].values()) for r in rows if r.get('temps_c')]
    if temps:
        print('max CPU-zone temperature: first %.1f  max %.1f  last %.1f C' % (temps[0], max(temps), temps[-1]))
    la = [r['load'][0] for r in rows if r.get('load')]
    if la:
        print('load average(1 min): max %.2f  last %.2f' % (max(la), la[-1]))


if __name__ == '__main__':
    main()
