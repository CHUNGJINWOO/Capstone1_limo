import json, glob, os, collections
rows = []
for r in glob.glob('d5_*/runs/*/'):
    ev = r + 'net_status.jsonl.events'; cl = r + 'central.log'
    if not os.path.exists(ev) or not os.path.exists(cl): continue
    try: E = [json.loads(x) for x in open(ev) if x.startswith('{')]
    except Exception: continue
    E = [e for e in E if e.get('event') == 'clock_gate']
    if not E: continue
    t0 = E[0]['t_wall']
    health = next((e['t_wall'] for e in E if e['reason'] in ('CLOCK_PROBE_MISSING', 'OK')), None)
    ok = next((e['t_wall'] for e in E if e['ok']), None)
    to = 'DEPTH_DELIVERY_STARTUP_TIMEOUT' in open(cl, errors='replace').read()
    env = open(r + 'env.txt').read() if os.path.exists(r + 'env.txt') else ''
    netem = env.split('netem=')[1].split()[0] if 'netem=' in env else '?'
    rows.append((r.split('/')[0].split('_2026')[0], r.split('/')[2], None if health is None else health - t0, None if ok is None else ok - t0, to, netem))
print('runs with clock events:', len(rows))
for cond in ('timeout', 'no_timeout'):
    sel = [x for x in rows if x[4] == (cond == 'timeout')]
    h = collections.Counter(); 
    for x in sel: h['never' if x[3] is None else int(x[3])] += 1
    print(cond, len(sel), 'first clock OK after net start [s, floor]:', sorted(h.items(), key=lambda kv: (kv[0] == 'never', kv[0] if kv[0] != 'never' else 0)))
print('--- timeout runs')
for x in sorted(rows, key=lambda x: x[0]):
    if x[4]: print(' ', x[0], x[1], 'edge_health=%s ok=%s netem=%s' % (x[2] and round(x[2], 2), x[3] and round(x[3], 2), x[5]))
n = [x for x in rows if x[5] == 'none']
print('netem=none runs', len(n), 'timeouts', sum(x[4] for x in n))
clean = [x for x in rows if x[5] == 'none' and 'asym' not in x[1] and 'failclosed' not in x[1]]
h = collections.Counter('never' if x[2] is None else round(x[2]*2)/2 for x in clean)
print('clean runs', len(clean), 'timeouts', sum(x[4] for x in clean))
print('edge health arrival after net start (0.5 s bins):', sorted(h.items(), key=lambda kv: (kv[0]=='never', 0 if kv[0]=='never' else kv[0])))
for lo, hi in ((0,5),(5,7.9),(7.9,99)):
    s=[x for x in clean if x[3] is not None and lo<=x[3]<hi]; print('clean: first OK in [%s,%s) s: %d runs, %d timeouts'%(lo,hi,len(s),sum(x[4] for x in s)))
