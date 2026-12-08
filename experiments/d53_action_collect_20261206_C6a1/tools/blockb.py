#!/usr/bin/env python3
"""[노트북] 블록 B 보조: 목표 보내기·취소·감시·큐 입력. 로봇에는 웹 API 로만 접근한다(최종 /cmd_vel 구독 없음).
  blockb.py goal <이름> x y yaw   blockb.py cancel <mission_id>   blockb.py watch <mission_id> [초]   blockb.py cue <FIFO 에 쓸 줄>   blockb.py status
"""
import json, os, sys, time, uuid
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from webapi import api, robot
FIFO = os.environ.get('CUE_FIFO', '')

def snap():
    st = robot().get('state') or {}
    loc = st.get('localization') or {}; sf = ((st.get('onboard') or {}).get('safety')) or {}
    po = st.get('pose') or {}
    return dict(loc=loc.get('status'), match=loc.get('match_ratio'), x=po.get('x'), y=po.get('y'), yaw=po.get('yaw_rad'),
                safety=sf.get('state'), latched=sf.get('latched'), reason=sf.get('reason'), motor=((st.get('onboard') or {}).get('motor') or {}).get('output'),
                volt=(st.get('battery') or {}).get('voltage'), mission=(st.get('mission') or {}).get('status') if isinstance(st.get('mission'), dict) else st.get('mission'))

def main():
    c = sys.argv[1]
    if c == 'cue':
        with open(FIFO, 'w') as f: f.write(sys.argv[2] + '\n')
    elif c == 'status':
        print(json.dumps(snap(), ensure_ascii=False))
    elif c == 'goal':
        name, x, y, yaw = sys.argv[2], *map(float, sys.argv[3:6])
        _, lk = api('/robots/limo/lock', {'action': 'renew', 'ttl_s': 300})
        v = (api('/robots/limo/navigation', role='viewer')[1]) or {}
        rq = v.get('request') or {}
        body = {'robot_id': 'limo', 'type': 'navigate_to_pose', 'idempotency_key': 'd53-' + uuid.uuid4().hex,
                'goal': {'frame_id': 'map', 'x': x, 'y': y, 'yaw_rad': yaw}, 'note': 'd53 block B ' + name,
                'lease_epoch': lk['epoch'], 'expected_map_version_id': rq.get('map_version_id'), 'expected_navigation_request_id': rq.get('request_id')}
        code, m = api('/missions', body); print(code, json.dumps(m, ensure_ascii=False)[:400])
    elif c == 'cancel':
        print(api('/missions/%s/cancel' % sys.argv[2], {})[0])
    elif c == 'watch':
        mid, secs = sys.argv[2], float(sys.argv[3]) if len(sys.argv) > 3 else 60
        t0 = time.time()
        while time.time() - t0 < secs:
            code, m = api('/missions/' + mid); s = snap()
            print('%5.1f %s %s | %s' % (time.time() - t0, (m or {}).get('status'), (m or {}).get('detail', ''), json.dumps(s, ensure_ascii=False)), flush=True)
            if (m or {}).get('status') in ('SUCCEEDED', 'FAILED', 'CANCELED', 'CANCELLED', 'EXPIRED', 'REJECTED'): break
            time.sleep(1.0)

def cue(line):
    with open(FIFO, 'w') as f: f.write(line + '\n')

def goal(name, x, y, yaw):
    _, lk = api('/robots/limo/lock', {'action': 'renew', 'ttl_s': 300})
    rq = ((api('/robots/limo/navigation', role='viewer')[1]) or {}).get('request') or {}
    body = {'robot_id': 'limo', 'type': 'navigate_to_pose', 'idempotency_key': 'd53-' + uuid.uuid4().hex,
            'goal': {'frame_id': 'map', 'x': x, 'y': y, 'yaw_rad': yaw}, 'note': 'd53 block B ' + name,
            'lease_epoch': lk['epoch'], 'expected_map_version_id': rq.get('map_version_id'), 'expected_navigation_request_id': rq.get('request_id')}
    code, m = api('/missions', body)
    return (m or {}).get('mission_id') if code in (200, 201) else None

def bad(s):
    return s['safety'] != 'NORMAL' or s['latched'] or s['loc'] != 'CONFIRMED'

def b1(name, x, y, yaw, move_m=0.5, timeout=40):
    """이동 중 웹 취소로 정지 명령. 구간 열기 → 목표 → 움직임 확인 → 큐(빈 Enter) 바로 뒤 취소 → 정지 관찰 → 원인·끝."""
    s0 = snap(); cue('e command_stop'); cue('c goal %s 으로 가 | target=%s' % (name, name))
    mid = goal(name, x, y, yaw)
    if not mid: cue('d abort goal refused'); print('GOAL_REFUSED'); return
    t0 = time.time(); moved = False
    while time.time() - t0 < timeout:
        time.sleep(0.5); s = snap()
        if bad(s): print('ABNORMAL', s); api('/missions/%s/cancel' % mid, {}); cue('s safety_latch' if s['latched'] else 'n abnormal %s' % s); cue('d fail abnormal'); return
        if s['x'] is not None and math.hypot(s['x'] - s0['x'], s['y'] - s0['y']) > move_m: moved = True; break
        if api('/missions/' + mid)[1].get('status') in ('SUCCEEDED', 'FAILED', 'CANCELED'): break
    if not moved:
        api('/missions/%s/cancel' % mid, {}); cue('d abort never moved'); print('NOT_MOVED'); return
    cue('p stop 멈춰'); cue(''); api('/missions/%s/cancel' % mid, {})
    t1 = time.time(); st = None
    while time.time() - t1 < 15:
        time.sleep(0.5); st = api('/missions/' + mid)[1].get('status')
        if st in ('CANCELED', 'SUCCEEDED', 'FAILED'): break
    time.sleep(1.5); s = snap()
    print(name, 'mission', st, 'pose', round(s['x'], 2), round(s['y'], 2), 'safety', s['safety'], s['latched'], 'match', s['match'])
    if bad(s): cue('d fail abnormal after stop'); print('ABNORMAL_AFTER'); return
    cue('s command_stop'); cue('d ok web cancel while moving (%s)' % name)

def b2(name, x, y, yaw, timeout=120, behavior='goal_stop', extra=''):
    """목표 도착 시험: 구간 → 목표 → 성공까지 감시 → 정지 원인 goal_arrival. 실패·이상이면 취소하고 끝."""
    cue('e %s%s' % (behavior, extra)); cue('c goal %s 으로 가 | target=%s' % (name, name))
    mid = goal(name, x, y, yaw)
    if not mid: cue('d abort goal refused'); print('GOAL_REFUSED'); return None
    t0 = time.time(); st = None
    while time.time() - t0 < timeout:
        time.sleep(1.0); s = snap(); st = api('/missions/' + mid)[1].get('status')
        if bad(s):
            print('ABNORMAL', s); api('/missions/%s/cancel' % mid, {}); cue('n abnormal %s' % json.dumps(s, ensure_ascii=False)); cue('d fail abnormal'); return None
        if st in ('SUCCEEDED', 'FAILED', 'CANCELED', 'EXPIRED'): break
    if st != 'SUCCEEDED':
        api('/missions/%s/cancel' % mid, {}); time.sleep(3); cue('n mission %s after %.0fs' % (st, time.time() - t0)); cue('d fail mission %s' % st); print(name, 'NOT_SUCCEEDED', st); return None
    time.sleep(2.0); s = snap()
    print(name, 'SUCCEEDED %.0fs' % (time.time() - t0), 'pose', round(s['x'], 2), round(s['y'], 2), 'match', s['match'])
    cue('s goal_arrival'); cue('d ok arrived %s' % name); return mid

import math
a = sys.argv
if a[1] == 'b2': b2(a[2], *map(float, a[3:6]))
elif a[1] == 'b1': b1(a[2], *map(float, a[3:6]))
else: main()
