#!/usr/bin/env python3
"""MAPPING 모드 → START 후 N 초 동안 세션 상태를 기록(재현용). 사용: s0_start_probe.py <run> <out> [초]"""
import json, os, signal, subprocess, sys, threading, time, uuid
from pathlib import Path
from s0_api import Fleet
run, out = sys.argv[1], Path(sys.argv[2]); out.mkdir(parents=True); dur = float(sys.argv[3]) if len(sys.argv) > 3 else 25
f = Fleet(run)
probe = subprocess.Popen(['bash', '-c', f'source /opt/ros/humble/setup.bash; ROS_DOMAIN_ID=231 ROS_LOCALHOST_ONLY=1 exec python3 {Path(__file__).parent}/s0_wd_probe.py {out}/wd.jsonl'], start_new_session=True)
res = {}
try:
    f.wait(lambda: (lambda r: r.get('online') and (r['state'].get('motion_watchdog') or {}).get('state') == 'MOTION_AUTHORIZED')(f.robot()), 90)
    ep = f.lease('acquire')[1]; ep = (ep.get('lease') or ep)['epoch']
    stop = threading.Event()
    threading.Thread(target=lambda: [f.req('POST', f'/robots/{f.rid}/lock', {'action': 'renew', 'ttl_s': 60}) for _ in iter(lambda: stop.wait(15), True)], daemon=True).start()
    f.set_mode('MAPPING', ep)
    f.wait(lambda: ((f.mode() or {}).get('operating_mode') or {}).get('transition', {}).get('state') in ('ACTIVE', 'FAILED'), 60)
    st, r = f.req('POST', f'/robots/{f.rid}/mapping', {'action': 'START', 'epoch': ep, 'idempotency_key': uuid.uuid4().hex})
    res['start'] = [st, r]; t0 = time.time(); series = []
    while time.time() - t0 < dur:
        m = f.mapping() or {}; w = ((f.robot() or {}).get('state') or {}).get('mapping_worker') or {}
        series.append({'t': time.time(), 'session': m.get('state'), 'worker': w.get('status'), 'detail': w.get('detail'), 'goal': (w.get('goal') or {}).get('status'), 'attempted': w.get('attempted_goals')})
        time.sleep(0.5)
    res['series'] = series
    stop.set()
finally:
    os.killpg(probe.pid, signal.SIGINT); probe.wait(timeout=10)
(out / 'probe.json').write_text(json.dumps(res, ensure_ascii=False, indent=1))
last = res.get('series', [{}])[-1]
print('final', last)
