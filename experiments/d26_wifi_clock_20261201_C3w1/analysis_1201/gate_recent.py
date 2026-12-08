import json, sys
rows = [json.loads(l) for l in open(sys.argv[1]) if l.startswith('{')]
ok = [bool(r['adapter']['clock_sync'].get('ok')) for r in rows]; con = [bool(r['adapter']['connected']) for r in rows]
def runs(v, key):
    out, s = [], None
    for r, x in zip(rows, v):
        if x and s is None: s = r['t_mono']
        if not x and s is not None: out.append(r['t_mono'] - s); s = None
    if s is not None: out.append(rows[-1]['t_mono'] - s)
    return out
span = rows[-1]['t_mono'] - rows[0]['t_mono']
for n, v in (('clock_ok', ok), ('connected', con)):
    r = runs(v, n); print('%-9s %.0f%% of rows | periods %d longest %.1f s total %.1f s of %.0f s' % (n, 100*sum(v)/len(v), len(r), max(r, default=0), sum(r), span))
a = rows[-1]['adapter']; c = a['counts']
print('now connected', a['connected'], a['clock_sync'].get('reason'), 'cuts', a['clock_sync'].get('cuts'))
print('ok counts', {k: v for k, v in c.items() if k.endswith('_ok')})
