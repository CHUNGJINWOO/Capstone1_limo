#!/usr/bin/env python3
"""STALL_PENDING 동안의 명령 경로 실측(시뮬 전용, Domain 231): 자동 맵핑 주행 중 정체(바퀴만 회전)를 주입하고
  Gate 상태(state·cmd_vx_in/out·cmd_blocked·fault_latched), Watchdog(state·last_output·trips), 구동 입력(/limo_driver/cmd_vel),
  Agent worker·서버 세션·운용 모드·SLAM 노드를 시간순으로 기록한다. 속도 상위 토픽(/cmd_vel_raw, nav 채널)은 구독하지 않는다
  (구독하면 맵핑이 차단된다) — 그 단계의 값은 Watchdog last_output 과 Gate cmd_vx_in 으로 읽는다.
--after pause_save 이면 정체 해제 뒤 PAUSE → SAVE → STOP 을 시도해 세션·지도 보존 여부를 확인한다.
사용: s0_stall_probe.py <run> <결과 폴더(신규)> [--stall-s 12] [--after pause_save|none]"""
import argparse, json, sys, threading, time, uuid
from pathlib import Path
import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray, String
from s0_api import Fleet

ap = argparse.ArgumentParser(); ap.add_argument('run'); ap.add_argument('out'); ap.add_argument('--stall-s', type=float, default=12); ap.add_argument('--after', default='pause_save')
ap.add_argument('--fault', default='{"stall": true}'); ap.add_argument('--clear', default='{"stall": false}')
a = ap.parse_args(); out = Path(a.out); out.mkdir(parents=True); f = Fleet(a.run)
T = open(out / 'timeline.jsonl', 'w', buffering=1); lk = threading.Lock(); S = {'dist': 0.0, 'xy': None, 'v': 0.0}


def rec(k, **kw):
    with lk:
        T.write(json.dumps({'t': time.time(), 'k': k, **kw}, ensure_ascii=False, default=str) + '\n')


rclpy.init(); n = rclpy.create_node('s0_stall_probe')
last_g = [None]


def on_gate(m):
    d = json.loads(m.data)
    rec('gate', state=d.get('state'), vin=d.get('cmd_vx_in'), vout=d.get('cmd_vx_out'), blocked=d.get('cmd_blocked'), latched=d.get('fault_latched'), wheel=d.get('wheel_vx'), lidar=d.get('lidar_speed'), sim_t=d.get('sim_time'))


def on_wd(m):
    d = json.loads(m.data); lo = d.get('last_output') or {}
    rec('wd', state=d.get('state'), out=lo.get('linear_x'), out_age=lo.get('age_s'), trips=d.get('trips'), reason=d.get('last_trip') or d.get('reason'), mode=(d.get('mode_policy') or {}).get('mode'), hold={k: (d.get('motion_hold') or {}).get(k) for k in ('latched', 'inhibit', 'episodes', 'resumes')} if (d.get('motion_hold') or {}).get('enabled') else None)


def on_truth(m):
    x, y, _, v, w = m.data[:5]
    if S['xy'] is not None:
        S['dist'] += ((x - S['xy'][0]) ** 2 + (y - S['xy'][1]) ** 2) ** 0.5
    S['xy'] = (x, y); S['v'] = v


n.create_subscription(String, '/stall_detector/status_json', on_gate, 100)
n.create_subscription(String, '/fleet/motion_watchdog/status', on_wd, 100)
n.create_subscription(Twist, '/limo_driver/cmd_vel', lambda m: rec('driver', v=round(m.linear.x, 4), w=round(m.angular.z, 4)), 100)
n.create_subscription(Float64MultiArray, '/sim/ground_truth', on_truth, 50)
pf = n.create_publisher(String, '/sim/fault', 10)
alive = threading.Event(); alive.set()
threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02) for _ in iter(alive.is_set, False)], daemon=True).start()
LEASE = {}


def keep():
    while alive.is_set():
        time.sleep(5)
        if LEASE.get('epoch') is not None:
            f.req('POST', f'/robots/{f.rid}/lock', {'action': 'renew', 'ttl_s': 60}, timeout=2)


def srv(label=None):
    m = f.mapping() or {}; r = f.robot() or {}; st = r.get('state') or {}; w = st.get('mapping_worker') or {}; md = (f.mode() or {}).get('operating_mode', {})
    nodes = sorted(x for x in n.get_node_names() if any(k in x for k in ('slam_toolbox', 'frontier')))
    d = {'session': m.get('state'), 'worker': w.get('status'), 'hold': w.get('hold'), 'detail': w.get('detail'), 'mode': md.get('mode'), 'active_goals': ((st.get('execution') or {}).get('nav2_goals') or {}).get('active_count'), 'nodes': nodes}
    rec('server', label=label, **d); return d


def op(action, **kw):
    body = {'action': action, 'epoch': LEASE['epoch'], 'idempotency_key': f'sp-{action}-{uuid.uuid4().hex[:6]}', **kw}
    if action != 'START':
        body['session_id'] = (f.mapping() or {}).get('session_id')
    st, res = f.req('POST', f'/robots/{f.rid}/mapping', body); rec('op', action=action, status=st, res=res); return st, res


def wait_session(*states, t=40):
    return f.wait(lambda: (lambda m: m if m.get('state') in states else None)(f.mapping() or {}), t, 0.3)


summary = {}
try:
    st, res = f.lease('acquire'); LEASE['epoch'] = ((res or {}).get('lease') or res).get('epoch')
    threading.Thread(target=keep, daemon=True).start()
    f.set_mode('MAPPING', LEASE['epoch'])
    assert f.wait(lambda: (lambda o: o.get('mode') == 'MAPPING' and (o.get('transition') or {}).get('state') == 'ACTIVE')((f.mode() or {}).get('operating_mode', {})), 60)
    time.sleep(1); op('START'); assert wait_session('MAPPING', 'UNKNOWN', 'FAILED', t=60)
    d0 = S['dist']; end = time.time() + 60
    while time.time() < end and not (S['dist'] - d0 > 0.3 and S['v'] > 0.1):
        time.sleep(0.05)
    assert S['v'] > 0.1, 'robot not driving'
    srv('before'); t0 = time.time(); rec('inject', fault=a.fault)
    for _ in range(3):
        pf.publish(String(data=a.fault)); time.sleep(0.02)
    for i in range(int(a.stall_s / 0.5)):
        time.sleep(0.5)
        if i in (3, int(a.stall_s / 0.5) - 1):
            srv(f'during_{i}')
    rec('clear', fault=a.clear)
    for _ in range(3):
        pf.publish(String(data=a.clear)); time.sleep(0.05)
    t1 = time.time(); time.sleep(8); summary['after_clear'] = srv('after_clear')
    moved = S['dist']; time.sleep(10); summary['moved_without_operator_after_clear_m'] = round(S['dist'] - moved, 3)
    if a.after == 'pause_save':
        st, res = op('PAUSE'); summary['pause'] = st
        m = wait_session('PAUSED', 'UNKNOWN', 'FAILED', 'STOPPED', t=30); summary['pause_state'] = m and m.get('state')
        st, res = op('SAVE', floor_id='paichai_mc_3f', area_id='paichai_mc_3f_sim'); summary['save'] = st
        if st == 202:
            m = f.wait(lambda: (lambda m: m if (m.get('command') or {}).get('action') == 'SAVE' and (m.get('command') or {}).get('status') in ('COMPLETED', 'FAILED', 'UNKNOWN') else None)(f.mapping() or {}), 90, 0.5)
            summary['save_result'] = m and (m.get('command') or {}).get('status'); summary['registered'] = m and m.get('registered')
        summary['after_save'] = srv('after_save')
finally:
    json.dump(summary, open(out / 'summary.json', 'w'), ensure_ascii=False, indent=1); print(json.dumps(summary, ensure_ascii=False)[:1500])
    alive.clear(); time.sleep(0.2); n.destroy_node(); rclpy.shutdown()
