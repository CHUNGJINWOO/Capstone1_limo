import json, glob, os, re
def lines(p):
    return open(p, errors='replace').read().splitlines() if os.path.exists(p) else []
print('%-44s %-9s %8s %10s %12s %10s' % ('run', 'kind', 'inject', 'proc_start', 'pub_ready', 'detect'))
for r in sorted(glob.glob('d5_*/runs/*clk-second/') + glob.glob('d5_*/runs/*clk-sensordup/') + glob.glob('d5_*/runs/*clk_second*/') + glob.glob('d5_*/runs/*sensordup*/') + glob.glob('d5_*/runs/*second*/')):
    ev = lines(r + 'events.txt')
    kind = 'second' if 'second' in r.split('/')[2] else 'sensordup'
    key = 'clock_second' if kind == 'second' else 'authz sensor_plausible'
    ti = next((float(l.split()[0]) for l in ev if l.split(' ', 1)[1] == key), None)
    if ti is None: continue
    det = None
    for l in lines(r + 'net_status.jsonl.events'):
        e = json.loads(l)
        if e['t_wall'] >= ti and (e['event'] == 'sensor_block' or (e['event'] == 'clock_gate' and not e['ok'])): det = e; break
    log = lines(r + ('clock_second.log' if kind == 'second' else 'authz.log'))
    ts = [float(m.group(1)) for l in log for m in [re.search(r'\[(\d{10}\.\d+)\]', l)] if m]
    print('%-44s %-9s %8s %10s %12s %10s' % (r.split('_2026')[0] + '/' + r.split('/')[2], kind, '0',
          ts and round((ts[0] - ti) * 1000), ts and round((ts[-1] - ti) * 1000), det and round((det['t_wall'] - ti) * 1000)))
    for l in log[:7]: print('      |', l[:190])
