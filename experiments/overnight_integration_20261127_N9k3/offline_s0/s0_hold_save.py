#!/usr/bin/env python3
"""v4 '안전 보류' 통합 확인(시뮬 전용, Domain 231). 자동 맵핑 주행 중 고장 → 주행만 정지·세션·SLAM 유지 → 자동 재개 없음 →
PAUSE → SAVE → 저장 파일 확인 → STOP. server_kill 은 서버를 죽여 UNKNOWN 이 된 뒤 로봇 쪽 CLI 저장 → 서버 재기동 → RECONCILE.
사용: s0_hold_save.py <run> <결과 폴더(신규)> <depth|lidar|server_kill>"""
import json, os, signal, subprocess, sys, threading, time, uuid
from pathlib import Path
import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float64MultiArray, String
from s0_api import Fleet

HERE = Path(__file__).resolve().parent; RUN = Path(sys.argv[1]).resolve(); OUT = Path(sys.argv[2]).resolve(); OUT.mkdir(parents=True); SC = sys.argv[3]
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
pf = node.create_publisher(String, '/sim/fault', 10); pd = node.create_publisher(Bool, '/sim/depth_enable', 10)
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


def inject(on):
    for _ in range(3):
        if SC == 'depth':
            pd.publish(Bool(data=not on))
        else:
            pf.publish(String(data=json.dumps({'lidar': not on})))
        time.sleep(0.05)


try:
    st, res = f.lease('acquire'); LEASE['epoch'] = ((res or {}).get('lease') or res).get('epoch')
    f.set_mode('MAPPING', LEASE['epoch'])
    assert f.wait(lambda: (lambda o: o.get('mode') == 'MAPPING' and (o.get('transition') or {}).get('state') == 'ACTIVE')((f.mode() or {}).get('operating_mode', {})), 60)
    time.sleep(1); op('START'); assert wait_session('MAPPING', 'UNKNOWN', 'FAILED', t=60).get('state') == 'MAPPING'
    d0 = S['dist']; end = time.time() + 60
    while time.time() < end and not (S['dist'] - d0 > 0.5 and abs(S['v']) > 0.05):
        time.sleep(0.05)
    check('전제: 맵핑 주행 중', abs(S['v']) > 0.05, S['dist'])
    time.sleep(8); t0 = time.time(); snap('before')
    if SC == 'server_kill':
        keep_on.clear()
        srv = next(p for p in Path('/proc').glob('[0-9]*') if f'fleet_server serve --data-dir {RUN}/fleet' in (p / 'cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace'))
        cmdline = (srv / 'cmdline').read_bytes().replace(b'\0', b' ').decode().split(); os.kill(int(srv.name), signal.SIGKILL)
    else:
        inject(True)
    time.sleep(10); t1 = time.time()
    check('고장 3 s 이후 시뮬 로봇 정지 유지', not moving(t0 + 3, t1), moving(t0 + 3, t1)[:3])
    check('고장 3 s 이후 비영 구동 명령 없음', not cmds(t0 + 3, t1), cmds(t0 + 3, t1)[:3])
    check('SLAM 프로세스 유지', 'slam_toolbox' in nodes(), nodes())
    if SC != 'server_kill':
        d = snap('during')
        check('세션 유지(MAPPING)·안전 보류 사유 보고', d['session'] == 'MAPPING' and d['worker'] == 'MAPPING' and d['hold'], d)
        inject(False); time.sleep(20); t2 = time.time()
        check('고장 해제 뒤 20 s 자동 재개 없음', not moving(t1 + 1, t2) and not cmds(t1 + 1, t2), moving(t1 + 1, t2)[:3])
        d = snap('after_clear'); check('보류 유지(자동 해제 없음)', d['hold'], d)
        st, res = op('PAUSE'); m = wait_session('PAUSED', 'UNKNOWN', 'FAILED', t=30)
        check('PAUSE → PAUSED', st == 202 and m and m.get('state') == 'PAUSED', (st, res, m))
        st, res = op('SAVE', floor_id='paichai_mc_3f', area_id='paichai_mc_3f_sim')
        m = f.wait(lambda: (lambda m: m if (m.get('command') or {}).get('action') == 'SAVE' and (m.get('command') or {}).get('status') in ('COMPLETED', 'FAILED', 'UNKNOWN') else None)(f.mapping() or {}), 90, 0.5)
        check('SAVE → 지도 등록', st == 202 and m and (m.get('command') or {}).get('status') == 'COMPLETED' and m.get('registered'), (st, res, m and m.get('detail')))
        check('저장 뒤에도 PAUSED·SLAM 유지', (f.mapping() or {}).get('state') == 'PAUSED' and 'slam_toolbox' in nodes(), snap('after_save'))
        st, res = op('STOP'); m = wait_session('STOPPED', 'UNKNOWN', t=40); time.sleep(2)
        check('STOP → STOPPED·SLAM 종료', m and m.get('state') == 'STOPPED' and 'slam_toolbox' not in nodes(), (m and m.get('state'), nodes()))
    else:
        cli = OUT / 'cli_save'; cli.mkdir()
        a = subprocess.run(['timeout', '60', 'ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', str(cli / 'map'), '--free', '0.196', '--ros-args', '-p', 'save_map_timeout:=10.0'], capture_output=True, text=True)
        b = subprocess.run(['timeout', '60', 'ros2', 'service', 'call', '/slam_toolbox/serialize_map', 'slam_toolbox/srv/SerializePoseGraph', f"{{filename: '{cli / 'graph'}'}}"], capture_output=True, text=True)
        log.write(json.dumps({'map_saver': a.stdout[-400:] + a.stderr[-400:], 'serialize': b.stdout[-300:]}) + '\n'); time.sleep(2)
        files = sorted(p.name for p in cli.iterdir())
        check('서버 상실 중 로봇 CLI 저장(map.yaml·pgm·posegraph·data)', {'map.yaml', 'map.pgm', 'graph.posegraph', 'graph.data'} <= set(files), files)
        subprocess.Popen(cmdline, cwd=str(HERE / 'server'), env=dict(os.environ, PYTHONPATH=str(HERE / 'server')), stdout=open(RUN / 'server_restart.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True)
        newp = f.wait(lambda: (f.robot() or {}).get('online'), 60, 1); check('서버 재기동·Agent 재접속', newp)
        for p in Path('/proc').glob('[0-9]*'):
            try:
                if f'fleet_server serve --data-dir {RUN}/fleet' in (p / 'cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace'):
                    with open(RUN / 'pgids', 'a') as g:
                        g.write(f'server {os.getpgid(int(p.name))}\n')
            except Exception:
                pass
        d = snap('after_restart'); check('UNKNOWN 보고·SLAM 유지·주행 없음', d['session'] == 'UNKNOWN' and 'slam_toolbox' in d['nodes'] and not cmds(t1, time.time()), d)
        st, res = f.lease('acquire'); LEASE['epoch'] = ((res or {}).get('lease') or res).get('epoch'); keep_on.set(); time.sleep(3)
        st, res = op('RECONCILE'); m = wait_session('STOPPED', 'UNKNOWN', t=60) if st == 202 else None
        m = f.wait(lambda: (lambda m: m if m.get('state') == 'STOPPED' else None)(f.mapping() or {}), 60, 0.5)
        time.sleep(2); check('RECONCILE → STOPPED·SLAM 종료', m and 'slam_toolbox' not in nodes(), (st, res, nodes()))
except Exception as exc:  # noqa: BLE001
    check('시나리오 실행 오류 없음', False, f'{type(exc).__name__}: {exc}')
finally:
    keep_on.clear(); inject(False) if SC != 'server_kill' else None
    fails = sum(not ok for _, ok in R); (OUT / 'summary.json').write_text(json.dumps({'scenario': SC, 'checks': R, 'fail': fails}, ensure_ascii=False, indent=1))
    print(f'{SC}: {len(R)} 항목, 실패 {fails}', flush=True); alive.clear(); time.sleep(0.2); node.destroy_node(); rclpy.shutdown()
