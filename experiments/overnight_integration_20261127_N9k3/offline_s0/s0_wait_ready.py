#!/usr/bin/env python3
"""스택이 준비될 때까지 기다린다. 0=준비, 3=Gate 래치(FAILSAFE) 또는 시간 초과 → 새 run 으로 재기동."""
import sys, time
from s0_api import Fleet
f = Fleet(sys.argv[1]); end = time.time() + 90
while time.time() < end:
    r = f.robot(); st = (r or {}).get('state') or {} if isinstance(r, dict) else {}
    g, w = st.get('safety_gate') or {}, st.get('motion_watchdog') or {}
    if g.get('fault_latched'):
        print('GATE LATCHED', g.get('status'), g.get('fault_code')); sys.exit(3)
    if r and r.get('online') and g.get('status') == 'NORMAL' and w.get('state') == 'MOTION_AUTHORIZED':
        time.sleep(5)
        g2 = ((f.robot() or {}).get('state') or {}).get('safety_gate') or {}
        if not g2.get('fault_latched'):
            print('READY'); sys.exit(0)
    time.sleep(1)
print('TIMEOUT', g, w); sys.exit(3)
