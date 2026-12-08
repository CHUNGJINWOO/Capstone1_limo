"""읽기 전용: wd.jsonl의 Watchdog 상태·nav_active 변화와 목표 결과를 기준 시각에 맞춰 보여 준다. 인자: <run 폴더>..."""
import json, os, sys
for run in sys.argv[1:]:
    ev = [(float(l.split(' ', 1)[0]), l.split(' ', 1)[1].strip()) for l in open(run + '/events.txt')] if os.path.exists(run + '/events.txt') else []
    marks = [t for t, c in ev if c == 'net_restart']
    t0 = marks[0] if marks else None
    rows = [json.loads(l) for l in open(run + '/wd.jsonl')]
    base = t0 or rows[0]['t']
    print('==', run, '| zero =', 'net_restart' if t0 else 'first record')
    items = []
    for line in open(run + '/driver_topics.jsonl'):
        d = json.loads(line)
        if d['topic'] == 'result':
            items.append((d['t'], 'goal %s %s %s' % (d['data'].get('outcome'), str(d['data'].get('request_id'))[:14], str(d['data'].get('code') or '')[:40])))
    last = None
    for r in rows:
        if r['kind'] != 'wd':
            continue
        boot = str(r.get('agent_boot_id') or '')
        k = (r.get('state'), r.get('nav_active'), boot.rsplit(':', 1)[-1])
        if k != last:
            items.append((r['t'], 'wd %s nav_active=%s bridge_boot=%s' % (k[0], k[1], k[2][:8])))
        last = k
    for t, c in ev:
        if not c.startswith('authz'):
            items.append((t, 'ctl ' + c[:50]))
    seen = False
    for t, s in sorted(items):
        if t0 is None or -20 <= t - base <= 60:
            print('  %+8.2f %s' % (t - base, s))
