#!/usr/bin/env python3
"""웹 자동 맵핑 E2E(오프라인 S0). 웹과 같은 HTTP API 만으로 조작하고 ROS 는 관측만 한다.
사용: s0_mapping_e2e.py <run> <결과 폴더(신규)> [--explore-s 90]  (스택은 s0_up.py 로 먼저 기동)"""
import argparse, json, math, os, signal, subprocess, sys, threading, time, uuid
from pathlib import Path
from s0_api import Fleet

ap = argparse.ArgumentParser(); ap.add_argument('run'); ap.add_argument('out'); ap.add_argument('--explore-s', type=float, default=60)
a = ap.parse_args(); out = Path(a.out); out.mkdir(parents=True)
f = Fleet(a.run); R = []; log = open(out / 'steps.jsonl', 'w', buffering=1)


def check(name, ok, detail=None):
    R.append((name, bool(ok))); log.write(json.dumps({'t': time.time(), 'check': name, 'ok': bool(ok), 'detail': detail}, ensure_ascii=False, default=str) + '\n')
    print(('PASS ' if ok else 'FAIL ') + name + ('' if ok else f'  :: {json.dumps(detail, ensure_ascii=False, default=str)[:400]}'), flush=True)


def op(action, epoch, sid=None, **kw):
    body = {'action': action, 'epoch': epoch, 'idempotency_key': f'e2e-{action}-{uuid.uuid4().hex[:8]}', **kw}
    if sid:
        body['session_id'] = sid
    st, res = f.req('POST', f'/robots/{f.rid}/mapping', body)
    log.write(json.dumps({'t': time.time(), 'op': action, 'status': st, 'res': res}, ensure_ascii=False, default=str) + '\n')
    return st, res


def mstate():
    return f.mapping() or {}


def wait_state(*states, t=40):
    return f.wait(lambda: (lambda m: m if m.get('state') in states else None)(mstate()), t)


def worker():
    return ((f.robot() or {}).get('state') or {}).get('mapping_worker') or {}


obs = subprocess.Popen(['bash', '-c', f'source /opt/ros/humble/setup.bash; ROS_DOMAIN_ID=231 ROS_LOCALHOST_ONLY=1 exec python3 {Path(__file__).parent}/s0_observe.py {out}/observe.jsonl'], start_new_session=True)
try:
    ready = f.wait(lambda: (lambda r: r.get('online') and (r['state'].get('safety_gate') or {}).get('status') == 'NORMAL' and (r['state'].get('motion_watchdog') or {}).get('state') == 'MOTION_AUTHORIZED')(f.robot()), 90)
    check('준비: 온라인·Gate NORMAL·Watchdog 허가', ready)
    if not ready:
        g = ((f.robot() or {}).get('state') or {}).get('safety_gate')
        sys.exit(f'스택 준비 실패(Gate {g}) — 새 run 으로 다시 기동 필요')
    st, res = f.set_mode('MAPPING', 999)
    check('lease 없이 MAPPING 모드 요청 거부', st == 409 and res.get('error', {}).get('code', res.get('code')) in ('lease_required',), (st, res))
    st, res = f.lease('acquire'); lease = (res or {}).get('lease') or res; epoch = lease.get('epoch')
    check('operator lease 획득', st == 200 and type(epoch) is int, (st, res))
    st, res = f.req('POST', f'/robots/{f.rid}/mapping', {'action': 'START', 'epoch': epoch, 'idempotency_key': 'nomode'})
    check('모드 전환 전 START 거부', st == 409, (st, res))
    st, res = f.req('POST', f'/robots/{f.rid}/mode', {'target': 'MAPPING', 'idempotency_key': uuid.uuid4().hex, 'epoch': epoch}, role='viewer')
    check('viewer 역할은 모드 변경 불가', st == 403, (st, res))
    stop_keep = threading.Event()
    def keep():                      # 웹 UI 처럼 제어권 임대를 주기적으로 갱신한다
        while not stop_keep.wait(15):
            f.req('POST', f'/robots/{f.rid}/lock', {'action': 'renew', 'ttl_s': 60})
    threading.Thread(target=keep, daemon=True).start()
    st, res = f.set_mode('MAPPING', epoch)
    check('MAPPING 모드 요청 접수', st == 202, (st, res))
    md = f.wait(lambda: (lambda m: m if (m.get('operating_mode') or {}).get('mode') == 'MAPPING' and ((m.get('operating_mode') or {}).get('transition') or {}).get('state') in ('ACTIVE', 'FAILED') else None)(f.mode()), 60)
    check('MAPPING 모드 전환 ACTIVE', md and md['operating_mode']['transition']['state'] == 'ACTIVE', f.mode())
    st, res = op('START', epoch, mode='NEW_MAP', limits={'max_duration_s': 600, 'max_goals': 20})
    check('START 접수', st == 202, (st, res)); sid = (res or {}).get('session_id')
    s = wait_state('MAPPING', 'FAILED', 'UNKNOWN', t=60)
    check('START → MAPPING', s and s['state'] == 'MAPPING', mstate())
    time.sleep(5); check('START 5 s 뒤에도 MAPPING 유지', mstate().get('state') == 'MAPPING', mstate())
    mp = f.wait(lambda: (lambda m: m if isinstance(m, dict) and m.get('version', 0) and m.get('meta') else None)(f.get(f'/robots/{f.rid}/map.json')), 40)
    check('웹 지도 수신(map.json version·meta)', mp, f.get(f'/robots/{f.rid}/map.json'))
    st, png = f.req('GET', f'/robots/{f.rid}/map.png', raw=True)
    check('웹 지도 PNG', st == 200 and png[:8] == b'\x89PNG\r\n\x1a\n', st)
    pose = f.wait(lambda: ((f.robot() or {}).get('state') or {}).get('pose'), 20)
    check('웹 로봇 위치', pose and (pose.get('x') is not None or pose.get('available') is not False), pose)
    time.sleep(a.explore_s)
    w = worker(); log.write(json.dumps({'worker_after_explore': w}, ensure_ascii=False, default=str) + '\n')
    check('탐색 종료 시점에도 세션 유지(MAPPING 또는 정상 종료)', w.get('status') in ('MAPPING', 'EXHAUSTED', 'STOPPED', 'PAUSED', 'COMPLETED'), {k: w.get(k) for k in ('status', 'detail', 'goal_outcomes', 'attempted_goals', 'stop_reason')})
    st, res = op('SAVE', epoch, sid, floor_id='paichai_mc_3f', area_id='paichai_mc_3f_sim')
    check('MAPPING 중 SAVE 거부(PAUSE 먼저)', st == 409, (st, res))
    st, res = op('PAUSE', epoch, sid)
    check('PAUSE 접수', st == 202, (st, res))
    s = wait_state('PAUSED', 'FAILED', t=60)
    check('PAUSE → PAUSED', s and s['state'] == 'PAUSED', mstate())
    check('PAUSE 결과에 정지 증거', s and s.get('result') is not None, s and {k: s.get(k) for k in ('result', 'detail')})
    log.write(json.dumps({'paused_session': s}, ensure_ascii=False, default=str) + '\n'); time.sleep(4)
    st, res = op('SAVE', epoch, sid, floor_id='paichai_mc_3f', area_id='paichai_mc_3f_sim')
    check('SAVE 접수', st == 202, (st, res))
    s = f.wait(lambda: (lambda m: m if m.get('registered') or m.get('state') == 'FAILED' else None)(mstate()), 90)
    check('SAVE → 지도 등록', s and s.get('registered'), mstate())
    check('SAVE 뒤에도 PAUSED 유지', s and s['state'] == 'PAUSED', s and s.get('state'))
    log.write(json.dumps({'saved_session': s}, ensure_ascii=False, default=str) + '\n')
    time.sleep(6)
    check('자동 RESUME 없음(6 s 뒤에도 PAUSED)', mstate().get('state') == 'PAUSED', mstate().get('state'))
    st, res = op('RESUME', epoch, sid)
    check('RESUME 접수', st == 202, (st, res))
    s = wait_state('MAPPING', 'FAILED', 'UNKNOWN', t=60); check('RESUME → MAPPING', s and s['state'] == 'MAPPING', mstate())
    time.sleep(8)
    st, res = op('STOP', epoch, sid); check('STOP 접수', st == 202, (st, res))
    s = wait_state('STOPPED', 'COMPLETED', 'FAILED', 'IDLE', t=60); check('STOP → 종료 상태', s and s['state'] in ('STOPPED', 'COMPLETED'), mstate())
    time.sleep(8)
    (out / 'final_mapping.json').write_text(json.dumps(mstate(), ensure_ascii=False, indent=1))
    (out / 'events.json').write_text(json.dumps(f.get('/events?limit=200'), ensure_ascii=False, indent=1))
finally:
    os.killpg(obs.pid, signal.SIGINT); obs.wait(timeout=15)
rows = [json.loads(l) for l in open(out / 'observe.jsonl')]
mx = rows[-1].get('max_abs', {}); gate_changes = [r for r in rows if 'gate_t' in r]; rows = [r for r in rows if 't' in r]
(out / 'gate_changes.json').write_text(json.dumps(gate_changes, indent=1))
steps = [json.loads(l) for l in open(out / 'steps.jsonl')]
t_stop = next((x['t'] for x in steps if x.get('check') == 'STOP → 종료 상태'), None)
t_paused = next((x['t'] for x in steps if x.get('check') == 'PAUSE → PAUSED'), None)
t_resume = next((x['t'] for x in steps if x.get('op') == 'RESUME'), None)
after = [r for r in rows if t_stop and r['t'] > t_stop + 3]
check('STOP 뒤 활성 Nav2 goal 0', after and all(not r['active_goals'] for r in after), after[-1] if after else None)
check('STOP 뒤 slam_toolbox·frontier 노드 없음', after and not after[-1]['mapping_nodes'], after[-1] if after else None)
paused = [r for r in rows if t_paused and t_resume and t_paused + 1 < r['t'] < t_resume]
check('PAUSED 동안 활성 goal 0', paused and all(not r['active_goals'] for r in paused), [r['active_goals'] for r in paused][-3:])
mv = [r for r in paused if r.get('truth') and abs(r['truth'][3]) + abs(r['truth'][4]) > 1e-3]
check('PAUSED 동안 시뮬 로봇 정지', not mv, mv[:3])
check('/cmd_vel 발행자 없음·driver 입력 발행자 = Gate(allow-motor) 또는 없음(잠금)', all(not r['writers_cmd_vel'] and r['writers_driver'] in ([], ['stall_detector_node']) for r in rows), [(r['writers_cmd_vel'], r['writers_driver']) for r in rows if r['writers_cmd_vel'] or r['writers_driver'] not in ([], ['stall_detector_node'])][:3])
(out / 'summary.json').write_text(json.dumps({'checks': R, 'max_abs_cmd': mx}, ensure_ascii=False, indent=1))
bad = [n for n, ok in R if not ok]
print(f'합계 {len(R)} 항목, 실패 {len(bad)}; max_abs_cmd={mx}')
sys.exit(1 if bad else 0)
