#!/usr/bin/env python3
"""UNKNOWN 맵핑 세션의 복구 시험: STOP 거부 확인 → lease 재획득 → 자동 재개 없음 → RECONCILE → STOPPED. 사용: s0_reconcile.py <run> <결과 jsonl>"""
import json, sys, time, uuid
from s0_api import Fleet
f = Fleet(sys.argv[1]); out = open(sys.argv[2], 'a'); R = []


def check(n, ok, d=None):
    R.append(bool(ok)); out.write(json.dumps({'t': time.time(), 'check': n, 'ok': bool(ok), 'detail': d}, ensure_ascii=False, default=str) + '\n')
    print(('PASS ' if ok else 'FAIL ') + n + ('' if ok else ' :: ' + json.dumps(d, ensure_ascii=False, default=str)[:400]))


def cmd(action, epoch, sid):
    return f.req('POST', f'/robots/{f.rid}/mapping', {'action': action, 'epoch': epoch, 'session_id': sid, 'idempotency_key': 'rc-' + uuid.uuid4().hex[:10]})


m = f.mapping(); sid = m.get('session_id'); check('시작 상태 UNKNOWN', m.get('state') == 'UNKNOWN', m)
st, res = f.lease('acquire'); epoch = ((res or {}).get('lease') or res or {}).get('epoch'); check('lease 재획득(새 epoch)', st == 200, (st, res))
time.sleep(5)
w = (f.robot()['state'].get('mapping_worker') or {}); check('lease 재획득만으로 자동 재개하지 않음', f.mapping().get('state') == 'UNKNOWN' and w.get('status') == 'UNKNOWN', w)
for a in ('RESUME', 'START', 'SAVE', 'STOP'):
    st, res = cmd(a, epoch, sid); check(f'UNKNOWN 에서 {a} 거부', st == 409, (st, res))
st, res = cmd('RECONCILE', epoch, sid); check('RECONCILE 접수', st in (200, 202), (st, res))
m = f.wait(lambda: (lambda m: m if m.get('state') not in ('RECONCILING',) else None)(f.mapping()), 60)
check('RECONCILE → STOPPED', m and m.get('state') == 'STOPPED', m)
time.sleep(6)
r = f.robot()['state']; check('RECONCILE 뒤 자동 재개 없음·goal 없음', f.mapping().get('state') == 'STOPPED' and (r.get('mapping_worker') or {}).get('status') in ('IDLE', 'STOPPED'), (r.get('mapping_worker'), r.get('nav2')))
f.lease('release')
print(f'{len(R)} 항목, 실패 {R.count(False)}')
