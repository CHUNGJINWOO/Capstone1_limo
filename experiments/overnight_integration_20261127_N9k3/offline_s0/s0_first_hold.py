#!/usr/bin/env python3
"""첫 안전 보류까지의 맵핑 시간·거리 측정(시뮬 전용, Domain 231). 고장 주입 없음. START → 최대 --limit s 관찰 → 보류·UNKNOWN 이
나타나면 그때의 Gate·Watchdog 상태를 기록 → PAUSE → SAVE → STOP. 사용: s0_first_hold.py <run> <결과 폴더(신규)> <limit_s>"""
import json, os, signal, subprocess, sys, threading, time, uuid
from pathlib import Path
import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float64MultiArray, String
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy
from s0_api import Fleet

HERE = Path(__file__).resolve().parent; RUN = Path(sys.argv[1]).resolve(); OUT = Path(sys.argv[2]).resolve(); OUT.mkdir(parents=True); LIMIT = float(sys.argv[3])
assert os.environ.get('ROS_DOMAIN_ID') == '231' and os.environ.get('ROS_LOCALHOST_ONLY') == '1'
f = Fleet(RUN); R = []; log = open(OUT / 'steps.jsonl', 'w', buffering=1)


def check(n, ok, d=None):
    R.append((n, bool(ok))); log.write(json.dumps({'t': time.time(), 'check': n, 'ok': bool(ok), 'detail': d}, ensure_ascii=False, default=str) + '\n')
    print(('PASS ' if ok else 'FAIL ') + n + ('' if ok else f' :: {json.dumps(d, ensure_ascii=False, default=str)[:500]}'), flush=True)


rclpy.init(); node = rclpy.create_node('s0_hold_probe'); S = {'move': [], 'cmd': [], 'dist': 0.0, 'xy': None, 'v': 0.0}


def truth(m):
    t = time.time(); x, y, _, v, w = m.data[:5]
    if S['xy'] is not None:
        S['dist'] += ((x - S['xy'][0]) ** 2 + (y - S['xy'][1]) ** 2) ** 0.5
    S['xy'] = (x, y); S['v'] = v; S['move'].append((t, v, w))


node.create_subscription(Float64MultiArray, '/sim/ground_truth', truth, 50)
node.create_subscription(Twist, '/limo_driver/cmd_vel', lambda m: S['cmd'].append((time.time(), m.linear.x, m.angular.z)), 50)
G = {'ep': [], 'on': None, 'wd': []}


def gate(m):
    d = json.loads(m.data); s = d.get('state'); t = time.time()
    if s == 'STALL_PENDING' and G['on'] is None:
        G['on'] = t
    elif s != 'STALL_PENDING' and G['on'] is not None:
        G['ep'].append((G['on'], t - G['on'], s)); G['on'] = None


def wd(m):
    d = json.loads(m.data); s = (d.get('state'), d.get('last_trip') or d.get('reason'), d.get('trips'), (d.get('mode_policy') or {}).get('mode'))
    mh = d.get('motion_hold') or {}
    if mh.get('enabled'):
        G['mh'] = {k: mh.get(k) for k in ('latched', 'episodes', 'resumes', 'latches', 'no_progress_streak', 'last_episode')}
    if not G['wd'] or G['wd'][-1][1] != s:
        G['wd'].append((time.time(), s))


node.create_subscription(String, '/stall_detector/status_json', gate, 50)
G['cells'] = []
node.create_subscription(OccupancyGrid, '/map', lambda m: G['cells'].append((time.time(), sum(1 for v in m.data if v >= 0))), QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
node.create_subscription(String, '/fleet/motion_watchdog/status', wd, 50)
alive = threading.Event(); alive.set()
threading.Thread(target=lambda: [rclpy.spin_once(node, timeout_sec=0.02) for _ in iter(alive.is_set, False)], daemon=True).start()
LEASE = {}; keep_on = threading.Event(); keep_on.set()


def keep():
    while alive.is_set():
        time.sleep(5)
        if keep_on.is_set() and LEASE.get('epoch') is not None:
            f.req('POST', f'/robots/{f.rid}/lock', {'action': 'renew', 'ttl_s': 60}, timeout=2)


threading.Thread(target=keep, daemon=True).start()
moving = lambda a, b: [(t, v, w) for t, v, w in list(S['move']) if a <= t <= b and (abs(v) > 0.005 or abs(w) > 0.02)]
cmds = lambda a, b: [(t, v, w) for t, v, w in list(S['cmd']) if a <= t <= b and (abs(v) > 1e-3 or abs(w) > 1e-3)]
nodes = lambda: sorted(n for n in node.get_node_names() if any(k in n for k in ('slam_toolbox', 'frontier')))


def snap(label):
    m = f.mapping() or {}; st = ((f.robot() or {}).get('state') or {}) if isinstance(f.robot(), dict) else {}; w = st.get('mapping_worker') or {}
    om = (f.mode() or {}).get('operating_mode', {}) if isinstance(f.mode(), dict) else {}
    d = {'session': m.get('state'), 'worker': w.get('status'), 'hold': w.get('hold'), 'slam_kept': w.get('slam_kept'), 'detail': w.get('detail'), 'mode': om.get('mode'), 'nodes': nodes()}
    log.write(json.dumps({'t': time.time(), 'snap': label, **d}, ensure_ascii=False) + '\n'); print(f'INFO {label}: {json.dumps(d, ensure_ascii=False)[:400]}', flush=True); return d


def op(action, **kw):
    body = {'action': action, 'epoch': LEASE['epoch'], 'idempotency_key': f'hs-{action}-{uuid.uuid4().hex[:6]}', **kw}
    if action != 'START':
        body['session_id'] = (f.mapping() or {}).get('session_id')
    st, res = f.req('POST', f'/robots/{f.rid}/mapping', body); log.write(json.dumps({'t': time.time(), 'op': action, 'status': st, 'res': res}, ensure_ascii=False, default=str) + '\n'); return st, res


def wait_session(*states, t=40):
    return f.wait(lambda: (lambda m: m if m.get('state') in states else None)(f.mapping() or {}), t, 0.3)


try:
    st, res = f.lease('acquire'); LEASE['epoch'] = ((res or {}).get('lease') or res).get('epoch')
    f.set_mode('MAPPING', LEASE['epoch'])
    assert f.wait(lambda: (lambda o: o.get('mode') == 'MAPPING' and (o.get('transition') or {}).get('state') == 'ACTIVE')((f.mode() or {}).get('operating_mode', {})), 60)
    time.sleep(1); t0 = time.time(); d0 = S['dist']; op('START', limits={'max_duration_s': 900, 'max_goals': 40}); assert wait_session('MAPPING', 'UNKNOWN', 'FAILED', t=60).get('state') == 'MAPPING'
    ended = None
    while time.time() - t0 < LIMIT and ended is None:
        time.sleep(0.5); m = f.mapping() or {}; w = (((f.robot() or {}).get('state') or {}).get('mapping_worker') or {})
        if w.get('hold') or m.get('state') != 'MAPPING' or w.get('status') in ('UNKNOWN', 'FAILED', 'PAUSED', 'IDLE'):   # STARTING 은 보고 지연
            ended = {'after_s': round(time.time() - t0, 1), 'hold': w.get('hold'), 'session': m.get('state'), 'worker': w.get('status'), 'detail': w.get('detail')}
    summary = {'ended': ended, 'observed_s': round(time.time() - t0, 1), 'dist_m': round(S['dist'] - d0, 2),
               'pending_episodes': [[round(a - t0, 2), round(b, 3), c] for a, b, c in G['ep'] if a >= t0], 'pending_open': G['on'] and round(G['on'] - t0, 2),
               'watchdog_changes': [[round(a - t0, 2), s] for a, s in G['wd'] if a >= t0]}
    cm = [c for t, c in G['cells'] if t >= t0]; slog = next(iter(sorted((RUN / 'agent_state/mapping_worker').glob('*/slam.log'))), None)
    summary['map'] = {'updates': len(cm), 'first_cells': cm[0] if cm else None, 'last_cells': cm[-1] if cm else None}
    summary['slam'] = {'beam_count_errors': slog.read_text(errors='replace').count('LaserRangeScan contains') if slog else None,
                       'cmd': json.loads((slog.parent / 'processes.json').read_text())[0]['cmd'][-4:] if slog else None}
    summary['motion_hold'] = G.get('mh'); summary['drv_nonzero_msgs'] = len(cmds(t0, time.time()))
    log.write(json.dumps(summary, ensure_ascii=False) + '\n'); print('SUMMARY', json.dumps(summary, ensure_ascii=False)[:3000], flush=True)
    t1 = time.time(); d = snap('end')
    if d['session'] == 'MAPPING':
        st, res = op('PAUSE'); m = wait_session('PAUSED', 'UNKNOWN', 'FAILED', t=30); check('PAUSE → PAUSED', m and m.get('state') == 'PAUSED', (st, res, m))
        st, res = op('SAVE', floor_id='paichai_mc_3f', area_id='paichai_mc_3f_sim')
        m = f.wait(lambda: (lambda m: m if (m.get('command') or {}).get('action') == 'SAVE' and (m.get('command') or {}).get('status') in ('COMPLETED', 'FAILED', 'UNKNOWN') else None)(f.mapping() or {}), 90, 0.5)
        check('SAVE → 지도 등록', m and (m.get('command') or {}).get('status') == 'COMPLETED' and m.get('registered'), (st, res, m and m.get('detail')))
        time.sleep(3); check('PAUSE 이후 구동 명령 없음', not cmds(t1 + 2, time.time()), cmds(t1 + 2, time.time())[:3])
        op('STOP'); check('STOP → STOPPED', wait_session('STOPPED', 'UNKNOWN', t=40).get('state') == 'STOPPED')
    else:
        check('세션 MAPPING 유지', False, d)
except Exception as exc:  # noqa: BLE001
    check('시나리오 실행 오류 없음', False, f'{type(exc).__name__}: {exc}')
finally:
    keep_on.clear()
    fails = sum(not ok for _, ok in R); (OUT / 'summary.json').write_text(json.dumps({'checks': R, 'fail': fails}, ensure_ascii=False, indent=1))
    print(f'first_hold: {len(R)} 항목, 실패 {fails}', flush=True); alive.clear(); time.sleep(0.2); node.destroy_node(); rclpy.shutdown()
