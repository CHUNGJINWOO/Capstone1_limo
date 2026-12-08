"""읽기 전용: 재시작 전후 식별자 변화(게이트 central_session·arm·목표, Edge boot/session/epoch, 바인더, 안전 Gate boot/fault_epoch).
인자: <run 폴더>... . 값이 바뀔 때만 한 줄. 기준 시각은 net_restart(없으면 첫 기록)."""
import json
import os
import sys

for run in sys.argv[1:]:
    marks = []
    if os.path.exists(run + '/events.txt'):
        marks = [float(l.split(' ', 1)[0]) for l in open(run + '/events.txt') if l.split(' ', 1)[1].strip() == 'net_restart']
    base = marks[0] if marks else None
    last = {}
    out = []
    for line in open(run + '/driver_topics.jsonl'):
        d = json.loads(line)
        g, t = d['data'], d['t']
        base = base or t
        if d['topic'] == 'gate':
            e = g.get('edge') or {}
            cur = {'gate.central': (g.get('central_session') or '')[:8], 'gate.state': g.get('state'), 'gate.armed': g.get('armed'),
                   'gate.arm_id': g.get('arm_id'), 'gate.active': (g.get('active') or {}).get('request_id'),
                   'gate.auth_id': (g.get('active') or {}).get('authorization_id'),
                   'gate.owned_goals': [u[:8] for u in g.get('owned_nav_goals') or []],
                   'gate.edge': (str(e.get('boot_id'))[:8], e.get('epoch'), e.get('fault_epoch'), e.get('binder'), e.get('state'))}
        elif d['topic'] == 'edge':
            b, a, s = g.get('binder') or {}, g.get('adapter') or {}, g.get('safety') or {}
            cur = {'binder': (b.get('binder_state'), b.get('binder_reason')), 'binder.session_gen': (b.get('session_id'), b.get('generation')),
                   'binder.auth_id': b.get('active_authorization_id'), 'edge.boot_fault_epoch': (str(b.get('edge_boot_id'))[:8], b.get('edge_fault_epoch')),
                   'edge.approved_epoch': (b.get('edge_approved'), b.get('approval_epoch')),
                   'adapter.epoch_boot': (a.get('epoch'), str(a.get('boot_id'))[:8]),
                   'safety.boot_fault': (str(s.get('boot_id'))[:8], s.get('fault_epoch'), s.get('safety_state'))}
        else:
            continue
        for k, v in cur.items():
            if k not in last or last[k] != v:
                if -4 <= t - base <= 15:
                    out.append((t - base, k, v, last.get(k, '(첫 값)')))
                last[k] = v
    print('==', os.path.basename(run))
    for dt, k, v, old in out:
        print('  %+7.2f %-22s %s  <- %s' % (dt, k, v, old))
    print('  마지막 값:', {k: last[k] for k in ('gate.central', 'gate.arm_id', 'gate.owned_goals', 'binder', 'binder.session_gen', 'edge.boot_fault_epoch', 'edge.approved_epoch', 'safety.boot_fault') if k in last})
