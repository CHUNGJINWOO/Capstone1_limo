"""DIAGNOSTIC (isolated sim only): try to reproduce the Gate status-publication stall ("E") with repeated process-start triggers.

usage: OVERLAY=<overlay> python3 repro_gate_stall.py <out_dir(new)> <port> <domain> [--rounds N]
Stack: fleet_control/tests/mode_e2e/stack_up.sh (NAV_LOCALIZATION=1, Gate candidate r12 wrapped by gate_trace.py), fixed map
(local_data/raw_results/phase3_stability_claude_20261121/fixed_map). Triggers per round (each marked in marks.jsonl):
  load     : web LOAD of the fixed map (the Agent's Localization Worker starts a new map_server + AMCL + lifecycle_bringup)
  agent    : SIGKILL + restart of the Agent (stack_proc.sh, harness-owned process group only)
  slam     : start then stop a standalone slam_toolbox process owned by this script
No motion is commanded (IDLE / NAVIGATION without goals); only timing is measured. analyse_gate_stall.py reads the output.
"""
import json, os, signal, subprocess, sys, time, urllib.error, urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent; REPO = HERE.parents[3]; FC = REPO / 'fleet_control'; MODE = FC / 'tests' / 'mode_e2e'
OUT = Path(sys.argv[1]).resolve(); PORT, DOMAIN = int(sys.argv[2]), sys.argv[3]
ROUNDS = int(sys.argv[sys.argv.index('--rounds') + 1]) if '--rounds' in sys.argv else 6
assert PORT not in (8080, 18190, 18191, 18192) and DOMAIN not in ('0', '77')
OUT.mkdir(parents=True, exist_ok=False); RUN = OUT / 'stack'
FIXED = REPO / 'local_data/raw_results/phase3_stability_claude_20261121/fixed_map'
R12 = REPO / 'experiments/safety_chain_fix_20261113/candidate_gate_r12/nodes/stall_detector_node.py'
env = dict(os.environ, NAV_LOCALIZATION='1', GATE_SCRIPT=str(HERE / 'gate_trace.py'), GATE_TRACE_TARGET=str(R12), GATE_TRACE_DIR=str(OUT / 'gate_trace'),
           GATE_INPUT_EXCL='fleet_motion_watchdog', GATE_INPUT_MAX_VX='0.20', GATE_INPUT_MAX_WZ='0.60')
subprocess.run([str(MODE / 'stack_up.sh'), str(RUN), str(PORT), DOMAIN], check=True, env=env, stdout=(OUT / 'stack_up.log').open('x'), stderr=subprocess.STDOUT)
os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID=DOMAIN)
WITNESS = subprocess.Popen([sys.executable, str(HERE / 'scan_witness.py'), str(OUT / 'witness.jsonl')], stdout=(OUT / 'witness.log').open('x'),
                           stderr=subprocess.STDOUT, start_new_session=True)
TOK = lambda n: (RUN / 'secrets' / f'{n}.token').read_text().strip()
marks = (OUT / 'marks.jsonl').open('x')


def mark(kind, **d): marks.write(json.dumps({'w': round(time.time(), 4), 'm': time.monotonic_ns(), 'k': kind, **d}) + '\n'); marks.flush()


def http(method, path, body=None, who='operator'):
    req = urllib.request.Request(f'http://127.0.0.1:{PORT}/api/v1{path}', data=None if body is None else json.dumps(body).encode(), method=method,
                                 headers={'Authorization': 'Bearer ' + TOK(who), 'Content-Type': 'application/json'})
    with urllib.request.urlopen(req, timeout=10) as r: return json.loads(r.read())


def proc(op, name): subprocess.run([str(MODE / 'stack_proc.sh'), str(RUN), op, name], check=False)


def wait(pred, t):
    end = time.monotonic() + t
    while time.monotonic() < end:
        try:
            if pred(): return True
        except Exception: pass
        time.sleep(.25)
    return False


def main():
    global epoch
    robot = lambda: http('GET', '/robots')['robots'][0]
    wait(lambda: robot().get('online') and robot().get('reconciled') and (robot().get('state') or {}).get('motion_watchdog', {}).get('state') == 'MOTION_AUTHORIZED', 120)
    code = ("import sys,json,os; sys.path.insert(0,sys.argv[1]); from fleet_server.map_registry import MapRegistry; d=sys.argv[3]; "
            "r=MapRegistry(sys.argv[2]+'/map_registry.db', sys.argv[2]+'/map_store'); rd=lambda n: open(os.path.join(d,n),'rb').read(); "
            "res=r.register_map_bundle(floor_id='paichai_c_1f', label='gate_stall_repro', yaml_bytes=rd('map.yaml'), pgm_bytes=rd('map.pgm'), "
            "posegraph_bytes=rd('graph.posegraph'), posegraph_data_bytes=rd('graph.data'), source_mode='SLAM_SAVED_BUNDLE', "
            "verification_status='UNVERIFIED', verification_evidence={'method':'isolated_repro'}, frame_id='map', actor='e2e-qa', actor_role='operator'); "
            "mv=res['map_version']['map_version_id']; r.link_map_version_area(mv, 'paichai_c_1f_c103_lounge', actor='e2e-qa'); "
            "r.verify_map_version(mv, status='VERIFIED', evidence={'method':'isolated_repro'}, actor='e2e-qa', actor_role='admin', reason='isolated repro map'); print(mv)")
    MV = subprocess.run([sys.executable, '-c', code, str(FC / 'server'), str(RUN / 'fleet'), str(FIXED)], capture_output=True, text=True).stdout.strip().splitlines()[-1]
    epoch = http('POST', f'/robots/iso_bench/lock', {'action': 'acquire', 'ttl_s': 300})['epoch']
    http('POST', '/robots/iso_bench/mode', {'target': 'NAVIGATION', 'epoch': epoch, 'idempotency_key': 'repro-nav'}); time.sleep(4)
    SLAM = '/opt/ros/humble/lib/slam_toolbox/async_slam_toolbox_node'
    SLAM_PARAMS = str(REPO / 'capstone_ws/src/limo_capstone/config/integrated_slam_params.yaml')
    mark('start', map=MV)
    for i in range(ROUNDS):
        for kind in ('load', 'agent', 'slam'):
            mark(kind + ':begin', round=i)
            if kind == 'load':
                try: http('POST', '/robots/iso_bench/navigation', {'action': 'LOAD', 'epoch': epoch, 'map_version_id': MV})
                except urllib.error.HTTPError as e: mark('load:error', err=f'{e.code} ' + e.read().decode('utf-8', 'replace')[:200])
                except Exception as e: mark('load:error', err=str(e)[:120])
                time.sleep(12)
            elif kind == 'agent':
                proc('kill', 'agent'); time.sleep(1); proc('start', 'agent')
                wait(lambda: robot().get('online') and robot().get('reconciled'), 60); time.sleep(4)
                try:
                    epoch = http('POST', '/robots/iso_bench/lock', {'action': 'acquire', 'ttl_s': 300})['epoch']
                    for tgt in ('IDLE', 'NAVIGATION'):      # an Agent restart leaves the robot in FAULT; FAULT -> IDLE -> NAVIGATION
                        try: http('POST', '/robots/iso_bench/mode', {'target': tgt, 'epoch': epoch, 'idempotency_key': f'repro-{tgt}-{i}'})
                        except urllib.error.HTTPError as e: mark('mode:error', target=tgt, err=f'{e.code} ' + e.read().decode('utf-8', 'replace')[:160])
                        time.sleep(4)
                except Exception as e: mark('agent:error', err=str(e)[:120])
            else:
                p = subprocess.Popen([SLAM, '--ros-args', '-r', '__node:=repro_slam', '-r', '/map:=/repro_map', '--params-file', SLAM_PARAMS, '-p', 'use_sim_time:=false'],
                                     stdout=(OUT / f'slam_{i}.log').open('x'), stderr=subprocess.STDOUT, start_new_session=True)
                time.sleep(8); os.killpg(p.pid, signal.SIGINT); p.wait(10); time.sleep(4)
            mark(kind + ':end', round=i)
    mark('end')


try:
    main()
finally:
    proc('stopall', 'x')
    os.killpg(WITNESS.pid, signal.SIGINT)

