#!/usr/bin/env python3
"""gate_output_gap_offline.py - Gate /cmd_vel output gaps from recorded runs (read-only).
For every run: the largest interval between consecutive /cmd_vel messages (a) within +-0.5 s of a fault entry (fault_epoch change in
/stall_detector/status_json) and (b) elsewhere. Runs with a Gate kill/restart are skipped (the Gate is down by design there).
A gap means the last command stays in effect downstream for that long (the Gate loop publishes every 20 ms when healthy).
usage: source /opt/ros/humble/setup.bash; PYTHONNOUSERSITE=1 python3 tools/gate_output_gap_offline.py <out.json> <run_id> [<run_id> ...]"""
import bisect, glob, json, os, sqlite3, sys
import numpy as np
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def one(rdir):
    db = glob.glob(rdir + '/bag/*.db3')[0]; c = sqlite3.connect(f'file:{db}?mode=ro', uri=True)
    q = lambda tp: list(c.execute("select m.timestamp,m.data from messages m join topics t on t.id=m.topic_id where t.name=? order by m.timestamp", (tp,)))
    ts = np.array([t for t, _ in q('/cmd_vel')], dtype=np.int64)
    if len(ts) < 3: return None
    fe, prev = [], None
    for t, d in q('/stall_detector/status_json'):
        e = json.loads(deserialize_message(d, String).data).get('fault_epoch')
        if prev is not None and e != prev: fe.append(t)
        prev = e
    gaps = np.diff(ts) * 1e-9; near = np.zeros(len(gaps), dtype=bool)
    for t in fe: near |= (ts[1:] >= t - 5e8) & (ts[:-1] <= t + 5e8)
    return dict(fault_entries=len(fe), max_gap_near_fault_ms=round(float(gaps[near].max()) * 1e3, 1) if near.any() else None,
                max_gap_elsewhere_ms=round(float(gaps[~near].max()) * 1e3, 1) if (~near).any() else None)


def main():
    out = {}
    for run in sys.argv[2:]:
        s = json.load(open(os.path.join(WS, 'runs', run, 'summary.json'))); rows = {}
        for k in s:
            if '/GR_' in k or 'O_impostor' in k: continue
            r = one(os.path.join(WS, 'runs', run, k))
            if r: rows[k] = r
        nf = [v['max_gap_near_fault_ms'] for v in rows.values() if v['max_gap_near_fault_ms'] is not None]; el = [v['max_gap_elsewhere_ms'] for v in rows.values() if v['max_gap_elsewhere_ms'] is not None]
        out[run] = dict(runs=len(rows), runs_with_fault=len(nf), near_fault_ms=dict(max=max(nf) if nf else None, p50=float(np.median(nf)) if nf else None, over_50=sum(1 for x in nf if x > 50), over_100=sum(1 for x in nf if x > 100)),
                        elsewhere_ms=dict(max=max(el) if el else None, p50=float(np.median(el)) if el else None, over_50=sum(1 for x in el if x > 50), over_100=sum(1 for x in el if x > 100)),
                        worst=sorted(((v['max_gap_near_fault_ms'] or 0, k) for k, v in rows.items()), reverse=True)[:3], per_run=rows)
        print(run, {k: v for k, v in out[run].items() if k != 'per_run'})
    json.dump(out, open(sys.argv[1], 'w'), indent=1)


if __name__ == '__main__':
    main()
