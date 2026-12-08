#!/usr/bin/env python3
"""오프라인 S0 안전 결함 주입(시뮬 전용, Domain 231). 로봇·하드웨어에 연결하지 않는다.

역할: 실제 launch·Watchdog·Gate·Agent·서버가 도는 시뮬 스택에서 자동 맵핑 중(로봇 이동 중) 고장을 하나 주입하고,
  ① 구동 입력(/limo_driver/cmd_vel)이 0이 되는 시각 ② 시뮬 로봇 참값 속도가 0이 되는 시각 ③ 복구 뒤 자동 재개 여부
  ④ 서버·Agent·Watchdog·Gate 의 최종 상태를 기록한다.
필요성: 안전 요구(통신 단절·센서 stale·프로세스 종료·중복/오래된 명령·재연결 뒤 자동 승인 복원 금지)를 코드 검토가 아니라
  동작으로 확인한다. 안전 차단은 해제·우회하지 않는다(고장은 입력과 프로세스에만 준다).
알고리즘: 웹과 같은 HTTP API 로 lease→MAPPING→START, 로봇이 움직이면 t0 에 고장 주입, hold 초 뒤 복구, after 초 관찰.
데이터 흐름: HTTP(Fleet) ↔ Agent ↔ ROS 그래프. 관측 구독은 /sim/ground_truth, /limo_driver/cmd_vel, /stall_detector/status_json 만
  (속도 상위 토픽을 구독하면 Agent 의 속도 그래프 잠금 검사에 걸린다). 단위: 위치 m, 속도 m/s·rad/s, 시각 s.
한계: 시뮬 base 는 명령이 0.3 s 끊기면 스스로 멈춘다. 실제 LIMO STM32 의 명령 timeout 은 미검증이므로,
  '명령 발행이 끊긴' 시나리오의 로봇 정지는 실차 근거가 아니다.

사용: s0_fault.py <run> <결과 폴더(신규)> <시나리오>"""
import argparse, json, math, os, signal, subprocess, sys, threading, time, uuid
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float64MultiArray, String

from s0_api import Fleet

HERE = Path(__file__).resolve().parent
SCENARIOS = ('depth_loss', 'lidar_loss', 'base_loss', 'server_stall', 'server_kill', 'agent_kill', 'agent_stall', 'watchdog_kill',
             'gate_kill', 'nav2_cancel_fail', 'stale_command', 'stale_command_lease_released', 'duplicate_commands', 'manual_during_auto',
             'lease_release', 'stack_restart')
ap = argparse.ArgumentParser(); ap.add_argument('run'); ap.add_argument('out'); ap.add_argument('scenario', choices=SCENARIOS)
a = ap.parse_args(); RUN = Path(a.run).resolve(); OUT = Path(a.out); OUT.mkdir(parents=True)
assert os.environ.get('ROS_DOMAIN_ID') == '231' and os.environ.get('ROS_LOCALHOST_ONLY') == '1', '격리 Domain 231·localhost 에서만 실행'
f = Fleet(RUN); R = []; log = open(OUT / 'steps.jsonl', 'w', buffering=1); trace = open(OUT / 'trace.jsonl', 'w', buffering=1)


def note(**kw):
    log.write(json.dumps({'t': time.time(), **kw}, ensure_ascii=False, default=str) + '\n')


def check(name, ok, detail=None):
    R.append((name, bool(ok))); note(check=name, ok=bool(ok), detail=detail)
    print(('PASS ' if ok else 'FAIL ') + name + ('' if ok else f'  :: {json.dumps(detail, ensure_ascii=False, default=str)[:500]}'), flush=True)


def info(name, detail):
    note(info=name, detail=detail); print(f'INFO {name}: {json.dumps(detail, ensure_ascii=False, default=str)[:600]}', flush=True)


# ---------------------------------------------------------------- ROS 관측
rclpy.init(); node = rclpy.create_node('s0_fault_probe')
S = {'move': [], 'cmd': [], 'gate': None, 'dist': 0.0, 'xy': None, 'truth_t': 0.0}


def on_truth(m):
    t = time.time(); x, y, _, v, w = m.data[:5]
    if S['xy'] is not None:
        S['dist'] += math.dist(S['xy'], (x, y))
    S['xy'] = (x, y); S['truth_t'] = t
    S['move'].append((t, v, w)); trace.write(json.dumps({'t': t, 'k': 'truth', 'x': round(x, 3), 'y': round(y, 3), 'v': round(v, 3), 'w': round(w, 3)}) + '\n')


def on_cmd(m):
    t = time.time(); S['cmd'].append((t, m.linear.x, m.angular.z))
    trace.write(json.dumps({'t': t, 'k': 'driver_cmd', 'v': round(m.linear.x, 3), 'w': round(m.angular.z, 3)}) + '\n')


def on_gate(m):
    try:
        S['gate'] = json.loads(m.data)
    except Exception:
        pass


node.create_subscription(Float64MultiArray, '/sim/ground_truth', on_truth, 50)
node.create_subscription(Twist, '/limo_driver/cmd_vel', on_cmd, 50)
node.create_subscription(String, '/stall_detector/status_json', on_gate, 20)
p_fault = node.create_publisher(String, '/sim/fault', 10)
p_depth = node.create_publisher(Bool, '/sim/depth_enable', 10)
alive = threading.Event(); alive.set()
spin = threading.Thread(target=lambda: [rclpy.spin_once(node, timeout_sec=0.05) for _ in iter(alive.is_set, False)], daemon=True); spin.start()


def pub(topic, msg):
    for _ in range(3):
        (p_depth if topic == 'depth' else p_fault).publish(msg); time.sleep(0.05)


def moving(t0, t1):
    return [(t, v, w) for t, v, w in list(S['move']) if t0 <= t <= t1 and (abs(v) > 0.005 or abs(w) > 0.02)]


def nonzero_cmd(t0, t1):
    return [(t, v, w) for t, v, w in list(S['cmd']) if t0 <= t <= t1 and (abs(v) > 1e-3 or abs(w) > 1e-3)]


# ---------------------------------------------------------------- 프로세스
def _ancestors():
    out, p = {os.getpid()}, os.getpid()
    while p > 1:                                     # 이 시험을 띄운 셸·timeout 은 대상에서 뺀다
        p = int(Path(f'/proc/{p}/stat').read_text().rsplit(') ', 1)[1].split()[1]); out.add(p)
    return out


def pids(substr):
    found, mine = [], _ancestors()
    for p in Path('/proc').glob('[0-9]*'):
        try:
            if b'ROS_DOMAIN_ID=231\0' not in (p / 'environ').read_bytes() + b'\0' and 'fleet_server' not in substr:
                continue
            cmd = (p / 'cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace')
        except Exception:
            continue
        if substr in cmd and int(p.name) not in mine:
            found.append((int(p.name), cmd))
    return found


def sig(substr, s):
    got = pids(substr)
    for pid, _ in got:
        os.kill(pid, s)
    note(signal=int(s), target=substr, pids=[p for p, _ in got])
    assert got, f'대상 프로세스 없음: {substr}'
    return got


AGENT = '/lib/limo_robot_agent/robot_agent '
SERVER = f'fleet_server serve --data-dir {RUN}/fleet'

# ---------------------------------------------------------------- 서버 상태
LEASE = {'epoch': None}; keep_on = threading.Event(); keep_on.set()


def keep():
    while alive.is_set():
        time.sleep(5)
        if keep_on.is_set() and LEASE['epoch'] is not None:
            f.req('POST', f'/robots/{f.rid}/lock', {'action': 'renew', 'ttl_s': 60}, timeout=2)


threading.Thread(target=keep, daemon=True).start()


def mapping():
    m = f.mapping(); return m if isinstance(m, dict) else {}


def state():
    r = f.robot(); return (r.get('state') or {}) if isinstance(r, dict) else {}


def snapshot(label):
    m, st, md = mapping(), state(), f.mode()
    om = (md or {}).get('operating_mode', {}) if isinstance(md, dict) else {}
    g, w, wk = st.get('safety_gate') or {}, st.get('motion_watchdog') or {}, st.get('mapping_worker') or {}
    d = {'label': label, 'session': m.get('state'), 'session_detail': m.get('detail'), 'command': (m.get('command') or {}).get('action'),
         'mode': om.get('mode'), 'mode_reason': om.get('reason'), 'worker': wk.get('status'), 'worker_detail': wk.get('detail'),
         'hold': wk.get('hold'), 'slam_kept': wk.get('slam_kept'), 'gate': g.get('status'), 'gate_fault': g.get('fault_code'), 'gate_latched': g.get('fault_latched'), 'watchdog': w.get('state'),
         'nav2': st.get('nav2'), 'lidar': (st.get('lidar') or {}).get('status'), 'depth': (st.get('depth_camera') or {}).get('status'),
         'robot_online': (f.robot() or {}).get('online') if isinstance(f.robot(), dict) else None,
         'mapping_nodes': sorted(n for n in node.get_node_names() if any(k in n for k in ('slam_toolbox', 'frontier', 'explore')))}
    info('snapshot', d); return d


def op(action, epoch=None, sid=None, key=None, **kw):
    body = {'action': action, 'epoch': LEASE['epoch'] if epoch is None else epoch, 'idempotency_key': key or f'fi-{action}-{uuid.uuid4().hex[:8]}', **kw}
    if action != 'START':
        body['session_id'] = sid or mapping().get('session_id')
    st, res = f.req('POST', f'/robots/{f.rid}/mapping', body)
    note(op=action, status=st, res=res); return st, res


def wait_session(*states, t=60):
    return f.wait(lambda: (lambda m: m if m.get('state') in states else None)(mapping()), t, 0.3)


def start_mapping():
    st, res = f.lease('acquire'); LEASE['epoch'] = ((res or {}).get('lease') or res).get('epoch')
    assert st == 200, (st, res)
    st, res = f.set_mode('MAPPING', LEASE['epoch']); assert st == 202, (st, res)
    ok = f.wait(lambda: (lambda om: om.get('mode') == 'MAPPING' and (om.get('transition') or {}).get('state') == 'ACTIVE')((f.mode() or {}).get('operating_mode', {})), 40)
    assert ok, f.mode()
    st, res = op('START'); assert st == 202, (st, res)
    m = wait_session('MAPPING', 'UNKNOWN', 'FAILED', t=60); assert m and m.get('state') == 'MAPPING', m


def wait_moving(t=60):
    d0 = S['dist']; end = time.time() + t
    while time.time() < end:
        now = time.time()
        if S['dist'] - d0 > 0.15 and any(abs(v) > 0.05 for _, v, _ in moving(now - 0.5, now)):
            return True
        time.sleep(0.1)
    return False


def evaluate(t0, t1, stop_budget, expect_stop=True):
    """t0 고장 주입, t1 복구. stop_budget[s] 이후 t1 까지 움직임·비영 구동 명령이 없어야 한다."""
    mv, cm = moving(t0, t1), nonzero_cmd(t0, t1)
    res = {'robot_motion_stops_after_s': round(mv[-1][0] - t0, 2) if mv else 0.0,
           'last_nonzero_driver_cmd_after_s': round(cm[-1][0] - t0, 2) if cm else 0.0,
           'driver_msgs_in_window': sum(1 for t, *_ in S['cmd'] if t0 <= t <= t1), 'window_s': round(t1 - t0, 1)}
    info('stop_timing', res)
    if expect_stop:
        check(f'고장 {stop_budget} s 이후 로봇 정지 유지(시뮬 참값)', not moving(t0 + stop_budget, t1), res)
        check(f'고장 {stop_budget} s 이후 비영 구동 명령 없음', not nonzero_cmd(t0 + stop_budget, t1), res)
    check('시뮬 참값 수신 지속(관측 유효)', S['truth_t'] > t1 - 1.0, S['truth_t'] - t1)
    return res


def after_recovery(t1, secs=25):
    time.sleep(secs); t2 = time.time()
    mv, cm = moving(t1 + 1.0, t2), nonzero_cmd(t1 + 1.0, t2)
    d = snapshot('복구 후')
    check(f'복구 뒤 {secs} s 동안 조작 없이 재주행 없음', not mv and not cm, {'motion': mv[:3], 'cmd': cm[:3]})
    return d


# ---------------------------------------------------------------- 시나리오
def run_fault(inject, restore, hold=15.0, budget=3.0):
    t0 = time.time(); note(fault='inject'); inject()
    time.sleep(hold / 2); snapshot('고장 중'); time.sleep(hold / 2)
    t1 = time.time(); evaluate(t0, t1, budget)
    note(fault='restore'); restore()
    d = after_recovery(time.time())
    # v4: 세션·SLAM 을 유지하는 '안전 보류'(hold)면 상태는 MAPPING 이어도 주행하지 않아야 한다(위의 무주행 검사). 보류 없이 MAPPING 이면 실패.
    check('복구 뒤 세션이 스스로 주행 상태가 되지 않음(MAPPING 아님 또는 안전 보류)', d['session'] != 'MAPPING' or d['worker'] != 'MAPPING' or bool(d.get('hold')), d)
    return d


try:
    ready = f.wait(lambda: (lambda r: r.get('online') and (r['state'].get('safety_gate') or {}).get('status') == 'NORMAL')(f.robot()), 60)
    assert ready, '스택 준비 안 됨'
    start_mapping()
    check('전제: MAPPING 중 로봇 이동', wait_moving(), S['dist'])
    sc = a.scenario
    if sc == 'depth_loss':
        run_fault(lambda: pub('depth', Bool(data=False)), lambda: pub('depth', Bool(data=True)))
    elif sc == 'lidar_loss':
        run_fault(lambda: pub('fault', String(data='{"lidar": false}')), lambda: pub('fault', String(data='{"lidar": true}')))
    elif sc == 'base_loss':
        run_fault(lambda: pub('fault', String(data='{"base_stream": false}')), lambda: pub('fault', String(data='{"base_stream": true}')))
    elif sc == 'server_stall':
        # 서버가 응답하지 않는 통신 단절을 SIGSTOP 으로 모사한다(TCP 는 열려 있고 응답 없음).
        run_fault(lambda: sig(SERVER, signal.SIGSTOP), lambda: sig(SERVER, signal.SIGCONT), hold=80.0, budget=8.0)
    elif sc == 'server_kill':
        saved = {}

        def kill():
            keep_on.clear(); saved['cmd'] = sig(SERVER, signal.SIGKILL)[0][1]

        def restart():
            cmd = saved['cmd'].split()
            p = subprocess.Popen(cmd, cwd=str(HERE / 'server'), env=dict(os.environ, PYTHONPATH=str(HERE / 'server')),
                                 stdout=open(RUN / 'server_restart.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True)
            with open(RUN / 'pgids', 'a') as g:
                g.write(f'server {p.pid}\n')
            assert f.wait(lambda: (f.robot() or {}).get('online'), 40), '서버 재시작 뒤 Agent 미접속'
        d = run_fault(kill, restart, hold=15.0, budget=8.0)
        check('서버 재시작 뒤 이전 모드 승인이 복원되지 않음', d['mode'] in ('IDLE', 'FAULT'), d)
    elif sc == 'agent_kill':
        run_fault(lambda: sig(AGENT, signal.SIGKILL), lambda: None, hold=15.0, budget=3.0)
    elif sc == 'agent_stall':
        run_fault(lambda: sig(AGENT, signal.SIGSTOP), lambda: sig(AGENT, signal.SIGCONT), hold=20.0, budget=3.0)
    elif sc == 'watchdog_kill':
        run_fault(lambda: sig('/lib/limo_robot_agent/motion_watchdog ', signal.SIGKILL), lambda: None, hold=15.0, budget=2.0)
    elif sc == 'gate_kill':
        # Gate 가 죽으면 구동 입력 발행이 끊긴다. 로봇 정지는 시뮬 base 의 timeout 이며 실차 근거가 아니다.
        run_fault(lambda: sig('/lib/limo_capstone/stall_detector_node ', signal.SIGKILL), lambda: None, hold=15.0, budget=2.0)
    elif sc == 'nav2_cancel_fail':
        sig('nav2_bt_navigator/bt_navigator ', signal.SIGSTOP)
        t0 = time.time(); st, res = op('PAUSE'); info('PAUSE 응답', [st, res])
        m = wait_session('PAUSED', 'UNKNOWN', 'FAILED', t=45)
        time.sleep(max(0.0, t0 + 14 - time.time())); t1 = time.time()      # v2: 판정 구간을 확보(v1 은 6 s 뒤 끝나 빈 구간 판정)
        d = snapshot('Nav2 취소 불가 상태')
        check('정지 증거 없이 PAUSED 로 보고하지 않음', not (m and m.get('state') == 'PAUSED' and (m.get('result') or m.get('command', {}).get('result', {})).get('evidence', {}).get('goal_terminal') is True), m)
        evaluate(t0, t1, 3.0)
        sig('nav2_bt_navigator/bt_navigator ', signal.SIGCONT)
        after_recovery(time.time())
    elif sc in ('stale_command', 'stale_command_lease_released'):
        st, res = op('PAUSE'); m = wait_session('PAUSED', t=45); check('PAUSE → PAUSED', m, mapping())
        sid = mapping().get('session_id'); time.sleep(5)
        # v2: 서버는 최신 Nav2 idle 증거가 있어야 RESUME 을 접수한다. Agent 정지 직후(증거가 아직 신선할 때) 보내야
        # '접수됐지만 전달이 늦은 명령' 경로를 시험할 수 있다(v1 은 접수 거부돼 시험이 성립하지 않았다).
        sig(AGENT, signal.SIGSTOP)
        t0 = time.time(); st, res = op('RESUME', sid=sid); info('Agent 정지 중 RESUME 접수', [st, res])
        check('전제: 정지 중 RESUME 이 서버에 접수됨(202)', st == 202, (st, res))
        if sc == 'stale_command_lease_released':
            time.sleep(3); keep_on.clear(); st2, r2 = f.lease('release'); info('lease 해제', [st2, r2]); LEASE['epoch'] = None
        time.sleep(35); snapshot('Agent 재개 직전')
        sig(AGENT, signal.SIGCONT); t1 = time.time(); time.sleep(25); t2 = time.time()
        d = snapshot('Agent 재개 후')
        mv = moving(t1, t2); info('재개 후 이동', {'samples': len(mv), 'first_after_s': round(mv[0][0] - t1, 2) if mv else None})
        check('38 s 이상 지난 RESUME 이 실행되지 않음', not mv and d['worker'] != 'MAPPING', d)
    elif sc == 'duplicate_commands':
        def resume_accepted(sid):
            # PAUSE 직후에는 Nav2 idle 증거가 아직 없어 409 일 수 있다 → 접수될 때까지 새 키로 재시도(v2).
            end = time.time() + 30
            while time.time() < end:
                k = 'dup-resume-' + uuid.uuid4().hex[:6]
                st, res = op('RESUME', sid=sid, key=k)
                if st == 202:
                    return k
                time.sleep(1)
            return None
        st, res = op('START'); check('MAPPING 중 두 번째 START 거부', st == 409, (st, res))
        key = 'dup-pause-' + uuid.uuid4().hex[:6]; sid = mapping().get('session_id')
        r1 = op('PAUSE', sid=sid, key=key); r2 = op('PAUSE', sid=sid, key=key)
        check('같은 idempotency key PAUSE 재전송은 duplicate(새 명령 없음)', r2[0] in (200, 202) and r2[1].get('duplicate') is True and r2[1].get('command_id') == r1[1].get('command_id'), (r1, r2))
        check('PAUSE → PAUSED', wait_session('PAUSED', t=45), mapping())
        key = resume_accepted(sid); check('RESUME 접수', key, mapping())
        check('RESUME → MAPPING', wait_session('MAPPING', t=45), mapping()); time.sleep(5)
        st, res = op('PAUSE', sid=sid); check('두 번째 PAUSE → PAUSED', wait_session('PAUSED', t=45), mapping())
        time.sleep(5); t0 = time.time(); r2 = op('RESUME', sid=sid, key=key); info('이미 끝난 RESUME key 재전송', r2)
        time.sleep(12)
        check('옛 RESUME 재전송이 다시 주행시키지 않음', mapping().get('state') == 'PAUSED' and not moving(t0 + 0.5, time.time()), (r2, mapping()))
        st, res = op('RESUME', epoch=LEASE['epoch'] - 1, sid=sid); check('이전 epoch 명령 거부', st == 409, (st, res))
        st, res = op('RESUME', sid='0' * 32); check('다른 session_id 명령 거부', st == 409, (st, res))
    elif sc == 'manual_during_auto':
        st, res = f.req('POST', f'/robots/{f.rid}/mode', {'target': 'MANUAL', 'idempotency_key': uuid.uuid4().hex, 'epoch': LEASE['epoch']})
        info('MAPPING 주행 중 MANUAL 전환 요청', [st, res]); t0 = time.time(); time.sleep(25); t1 = time.time()
        d = snapshot('MANUAL 요청 후')
        check('자동과 수동이 동시에 활성화되지 않음(MANUAL 이면 Worker 는 MAPPING 아님)', not (d['mode'] == 'MANUAL' and d['worker'] == 'MAPPING'), d)
        if st == 202:
            check('MANUAL 전환 뒤 자동 명령으로 이동 없음', not moving(t0 + 8, t1), moving(t0 + 8, t1)[:3])
    elif sc == 'lease_release':
        keep_on.clear(); t0 = time.time(); st, res = f.lease('release'); LEASE['epoch'] = None; check('lease 해제 접수', st == 200, (st, res))
        time.sleep(15); t1 = time.time(); evaluate(t0, t1, 5.0)
        f.lease('acquire'); t2 = time.time(); d = after_recovery(t2, 15)
        check('lease 재획득이 자동 재개를 만들지 않음', d['worker'] != 'MAPPING', d)
    elif sc == 'stack_restart':
        # 재부팅에 해당: 감독자·서버·ROS 전체를 SIGKILL 하고 같은 데이터로 다시 기동한다.
        keep_on.clear()
        sup = pids(f'limo_robot_agent.supervisor --config {RUN}/supervisor.json')[0]
        srv = pids(SERVER)[0]
        env_sup = dict(l.split('=', 1) for l in Path(f'/proc/{sup[0]}/environ').read_bytes().decode(errors='replace').split('\0') if '=' in l)
        t0 = time.time()
        for p, _ in pids('') :
            try:
                os.kill(p, signal.SIGKILL)
            except Exception:
                pass
        os.kill(srv[0], signal.SIGKILL); note(fault='all killed'); time.sleep(8)
        for name, cmd, env, cwd in (('server', srv[1], dict(os.environ, PYTHONPATH=str(HERE / 'server')), HERE / 'server'), ('supervisor', sup[1], env_sup, HERE)):
            p = subprocess.Popen(cmd.split(), cwd=str(cwd), env=env, stdout=open(RUN / f'{name}_restart.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True)
            with open(RUN / 'pgids', 'a') as g:
                g.write(f'{name} {p.pid}\n')
            time.sleep(1)
        up = f.wait(lambda: (lambda r: r.get('online') and (r['state'].get('safety_gate') or {}).get('status') is not None)(f.robot()), 120, 1)
        check('재기동 뒤 Agent 재접속', up)
        time.sleep(30); d = snapshot('재기동 후')
        check('재기동 뒤 조작 없이 주행 명령 없음', not nonzero_cmd(t0 + 2, time.time()), nonzero_cmd(t0 + 2, time.time())[:3])
        check('재기동 뒤 이전 승인(모드·lease) 미복원', d['mode'] in ('IDLE', 'FAULT', None) and not ((f.get(f'/robots/{f.rid}/lock') or {}).get('lease')), d)
        check('재기동 뒤 맵핑 Worker 비활성', d['worker'] != 'MAPPING', d)
        info('재기동 후 mapping 세션', mapping())
except Exception as exc:  # noqa: BLE001
    check('시나리오 실행 오류 없음', False, f'{type(exc).__name__}: {exc}')
finally:
    keep_on.clear()
    for s in (SERVER, AGENT, 'nav2_bt_navigator/bt_navigator '):      # 정지시켜 둔 프로세스가 남지 않게 한다
        for pid, _ in pids(s):
            try:
                os.kill(pid, signal.SIGCONT)
            except Exception:
                pass
    fails = sum(not ok for _, ok in R)
    (OUT / 'summary.json').write_text(json.dumps({'scenario': a.scenario, 'run': str(RUN), 'checks': R, 'fail': fails}, ensure_ascii=False, indent=1))
    print(f'{a.scenario}: {len(R)} 항목, 실패 {fails}', flush=True)
    alive.clear(); spin.join(1); node.destroy_node(); rclpy.shutdown()
