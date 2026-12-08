#!/usr/bin/env python3
"""S0 로봇 상태 요약(웹이 보는 값). 사용: s0_status.py <run> [대기초]"""
import json, sys, time
from s0_api import Fleet
f = Fleet(sys.argv[1]); time.sleep(float(sys.argv[2]) if len(sys.argv) > 2 else 0)
r = f.robot()
if not isinstance(r, dict):
    sys.exit(f'no robot view: {r}')
st = r.get('state') or {}
print('online', r.get('online'), '| reconciled', r.get('reconciled'), r.get('reconciliation_required'), '| mode', (f.mode() or {}).get('operating_mode', {}).get('mode'))
g, w, mp = st.get('safety_gate') or {}, st.get('motion_watchdog') or {}, st.get('motor_path') or (st.get('safety_gate') or {}).get('motor_path') or {}
print('gate', g.get('status'), 'fault', g.get('fault_latched'), g.get('fault_code'), 'rx_fresh', g.get('rx_fresh'))
print('watchdog', w.get('state'), w.get('reason'), '| motor_path', mp.get('status'), mp.get('cmd_vel_publishers'), mp.get('foreign_writers_seen'))
for k in ('depth_camera', 'lidar', 'base', 'speed_limits', 'mapping_worker', 'slam', 'localization'):
    if k in st:
        print(k, json.dumps(st[k], ensure_ascii=False)[:260])
rd = r.get('readiness') or {}
print('readiness', rd.get('status') or rd.get('state'), json.dumps(rd.get('reasons'), ensure_ascii=False)[:400])
ag = r.get('agent') or {}
print('agent', {k: ag.get(k) for k in ('mode', 'simulated', 'real_web_mapping', 'real_web_mapping_allow_motor', 'mapping_worker', 'velocity_selector', 'map_save')})
print('state keys', sorted(st)[:40])
