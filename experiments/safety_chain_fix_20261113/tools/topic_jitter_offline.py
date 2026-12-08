#!/usr/bin/env python3
"""topic_jitter_offline.py - arrival-interval statistics of /collision_monitor/memory_points and /collision_monitor/approach_footprint in recorded
bags (bag receive timestamps = what a subscriber on that machine saw), to choose heartbeat timeouts. Read-only.
usage: source /opt/ros/humble/setup.bash; PYTHONNOUSERSITE=1 python3 tools/topic_jitter_offline.py <out.json> <bag_dir> [...]"""
import json, sys, sqlite3, glob
import numpy as np
TOPICS = ('/collision_monitor/memory_points', '/collision_monitor/approach_footprint', '/collision_monitor/memory_status')
res = {}
for bag in sys.argv[2:]:
    db = glob.glob(bag + '/*.db3')
    if not db: continue
    c = sqlite3.connect(f'file:{db[0]}?mode=ro', uri=True); T = {n: i for i, n in c.execute('select id,name from topics')}
    for tp in TOPICS:
        if tp not in T: continue
        t = np.array([r[0] for r in c.execute('select timestamp from messages where topic_id=? order by timestamp', (T[tp],))]) * 1e-9
        if len(t) < 10: continue
        res.setdefault(tp, []).append(np.diff(t))
out = {}
for tp, L in res.items():
    d = np.concatenate(L)
    out[tp] = dict(bags=len(L), intervals=int(len(d)), median_ms=round(float(np.median(d)) * 1e3, 1), p99_ms=round(float(np.percentile(d, 99)) * 1e3, 1),
                   p999_ms=round(float(np.percentile(d, 99.9)) * 1e3, 1), max_ms=round(float(d.max()) * 1e3, 1),
                   count_over={str(th): int((d > th).sum()) for th in (0.10, 0.15, 0.25, 0.38, 0.5, 1.0)})
json.dump(out, open(sys.argv[1], 'w'), indent=1); print(json.dumps(out, indent=1))
