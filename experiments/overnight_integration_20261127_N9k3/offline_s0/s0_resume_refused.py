#!/usr/bin/env python3
"""'RESUME 거절' 경로 확인(시뮬 전용, Domain 231). 맵핑 → PAUSE → obstacle_memory 노드 SIGSTOP(Watchdog trip 없이 Agent 입장 검사만 실패)
→ RESUME → 서버 세션·Worker·SLAM 프로세스를 12 s 관찰. SLAM 이 남아 있으면 로봇 CLI 저장 → RECONCILE.
사용: s0_resume_refused.py <run> <결과 폴더(신규)>. 판정을 정해 두지 않고 관찰값을 기록한다."""
import json, os, signal, subprocess, sys, threading, time, uuid
from pathlib import Path
import rclpy
from s0_api import Fleet

RUN = Path(sys.argv[1]).resolve(); OUT = Path(sys.argv[2]).resolve(); OUT.mkdir(parents=True)
assert os.environ.get('ROS_DOMAIN_ID') == '231' and os.environ.get('ROS_LOCALHOST_ONLY') == '1'
f = Fleet(RUN); log = open(OUT / 'steps.jsonl', 'w', buffering=1); LEASE = {}
rclpy.init(); node = rclpy.create_node('s0_resume_probe'); alive = threading.Event(); alive.set()
threading.Thread(target=lambda: [rclpy.spin_once(node, timeout_sec=0.05) for _ in iter(alive.is_set, False)], daemon=True).start()


def keep():
    while alive.is_set():
        time.sleep(5)
        if LEASE.get('epoch') is not None:
            f.req('POST', f'/robots/{f.rid}/lock', {'action': 'renew', 'ttl_s': 60}, timeout=2)


threading.Thread(target=keep, daemon=True).start()
nodes = lambda: sorted(n for n in node.get_node_names() if any(k in n for k in ('slam_toolbox', 'frontier')))


def snap(label):
    m = f.mapping() or {}; st = ((f.robot() or {}).get('state') or {}); w = st.get('mapping_worker') or {}
    om = (f.mode() or {}).get('operating_mode', {})
    d = {'session': m.get('state'), 'command': {k: (m.get('command') or {}).get(k) for k in ('action', 'status')}, 'worker': w.get('status'),
         'worker_detail': w.get('detail'), 'session_detail': m.get('detail'), 'mode': om.get('mode'), 'watchdog': (st.get('motion_watchdog') or {}).get('state'), 'nodes': nodes()}
    log.write(json.dumps({'t': time.time(), 'snap': label, **d}, ensure_ascii=False) + '\n'); print(f'{label}: {json.dumps(d, ensure_ascii=False)}', flush=True); return d


def op(action, **kw):
    body = {'action': action, 'epoch': LEASE['epoch'], 'idempotency_key': f'rr-{action}-{uuid.uuid4().hex[:6]}', **kw}
    if action != 'START':
        body['session_id'] = (f.mapping() or {}).get('session_id')
    st, res = f.req('POST', f'/robots/{f.rid}/mapping', body); log.write(json.dumps({'t': time.time(), 'op': action, 'status': st, 'res': res}, ensure_ascii=False, default=str) + '\n')
    print(f'{action}: HTTP {st} {json.dumps(res, ensure_ascii=False, default=str)[:200]}', flush=True); return st, res


wait_session = lambda *s, t=40: f.wait(lambda: (lambda m: m if m.get('state') in s else None)(f.mapping() or {}), t, 0.3)
stopped = []
try:
    st, res = f.lease('acquire'); LEASE['epoch'] = ((res or {}).get('lease') or res).get('epoch'); f.set_mode('MAPPING', LEASE['epoch'])
    assert f.wait(lambda: (lambda o: o.get('mode') == 'MAPPING' and (o.get('transition') or {}).get('state') == 'ACTIVE')((f.mode() or {}).get('operating_mode', {})), 60), 'mode'
    time.sleep(1); op('START'); assert wait_session('MAPPING', 'UNKNOWN', 'FAILED', t=60).get('state') == 'MAPPING', 'start'
    time.sleep(20); op('PAUSE'); assert wait_session('PAUSED', 'UNKNOWN', 'FAILED').get('state') == 'PAUSED', 'pause'; time.sleep(3); snap('paused')
    for p in Path('/proc').glob('[0-9]*'):
        try:
            c = (p / 'cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace')
        except OSError:
            continue
        if str(RUN) in c and '/obstacle_memory_node ' in c:
            os.kill(int(p.name), signal.SIGSTOP); stopped.append(int(p.name))
    assert len(stopped) == 1, f'obstacle_memory pids {stopped}'
    time.sleep(4); snap('memory_stopped'); t0 = time.time(); op('RESUME')
    for i in range(12):
        time.sleep(1); d = snap(f'after_resume_{i + 1}s')
    if 'slam_toolbox' in d['nodes']:
        cli = OUT / 'cli_save'; cli.mkdir()
        subprocess.run(['timeout', '60', 'ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', str(cli / 'map'), '--free', '0.196', '--ros-args', '-p', 'save_map_timeout:=10.0'], capture_output=True)
        subprocess.run(['timeout', '60', 'ros2', 'service', 'call', '/slam_toolbox/serialize_map', 'slam_toolbox/srv/SerializePoseGraph', f"{{filename: '{cli / 'graph'}'}}"], capture_output=True)
        time.sleep(2); print('cli_save files:', sorted(p.name for p in cli.iterdir()), flush=True)
        for pid in stopped:
            os.kill(pid, signal.SIGCONT)
        stopped.clear(); time.sleep(3)
        if (f.mapping() or {}).get('state') == 'UNKNOWN':
            op('RECONCILE'); wait_session('STOPPED', t=60); time.sleep(2); snap('after_reconcile')
    else:
        files = sorted(str(p.relative_to(RUN)) for p in (RUN / 'agent_state').rglob('*') if p.suffix in ('.pgm', '.yaml', '.posegraph', '.data'))
        print('SLAM 종료됨. Agent 저장본:', files, flush=True)
except Exception as exc:  # noqa: BLE001
    print(f'ERROR {type(exc).__name__}: {exc}', flush=True); snap('error')
finally:
    for pid in stopped:
        os.kill(pid, signal.SIGCONT)
    alive.clear(); time.sleep(0.2); node.destroy_node(); rclpy.shutdown()
