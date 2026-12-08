#!/usr/bin/env python3
"""Real Gazebo (Office+LIMO, Open-RMF slotcar plugins) + RMF BuildingMap publisher + real Fleet Server/Agent + web SLAM + web rosbag E2E.
Derived from the 2026-11-17 web_test.py harness (kept in /tmp of that session); adds: LD_PRELOAD map-type shim (optional), the real RMF
building_map_server, periodic ROS graph snapshots, and post-run bag verification (verify_bag.py). Sim only: no real robot, no motor driver.
usage (through run.sh): run.sh <run_id> [--no-shim]    output: local_data/raw_results/rmf_map_bag_gazebo_20261117/<run_id>/ (git-ignored; contains test tokens)"""
import argparse, json, os, signal, subprocess, sys, threading, time, shutil
from pathlib import Path
from types import SimpleNamespace
HERE = Path(__file__).resolve().parent; root = HERE.parents[1]
sys.path.insert(0, str(root / 'fleet_control/server'))
from fleet_server.auth import Auth, init_tokens
from fleet_server.db import DB
from fleet_server.service import Fleet
from fleet_server.http_api import Servers
from fleet_server.map_registry import MapRegistry
import yaml
SHIM = root / 'fleet_control/rmf_adapter/rmf_map_shim/build/librmf_map_remap.so'
BUILDING = Path.home() / 'rmf_demos_humble/ws/install/rmf_demos_maps/share/rmf_demos_maps/office/office.building.yaml'


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('run_id'); ap.add_argument('--no-shim', action='store_true'); a = ap.parse_args()
    d = root / 'local_data/raw_results/rmf_map_bag_gazebo_20261117' / a.run_id; d.mkdir(mode=0o700, parents=True)
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or not os.environ.get('ROS_DOMAIN_ID'): raise SystemExit('isolated ROS domain required')
    init_tokens(str(d), str(d / 'tokens'), ['TEST-REC'])
    fleet = Fleet(DB(str(d / 'fleet.db')), SimpleNamespace(offline_after_s=6, command_ttl_s=120, resend_after_s=1))
    registry = MapRegistry(str(d / 'registry.db'), str(d / 'maps'))
    registry.create_facility('test-facility', 'Test Facility'); registry.create_building('test-building', 'test-facility', 'Test Building'); registry.create_floor('test-floor', 'test-building', 'L1')
    srv = Servers(fleet, Auth(str(d)), ['127.0.0.1'], 0, map_registry=registry); threading.Thread(target=srv.serve_forever, daemon=True).start()
    port = srv.srvs[0].server_address[1]
    info = {'url': f'http://127.0.0.1:{port}', 'token_dir': str(d / 'tokens'), 'output': str(d)}; (d / 'info.json').write_text(json.dumps(info))
    env = dict(os.environ); env['PYTHONPATH'] = str(root / 'fleet_control/agent/limo_robot_agent') + os.pathsep + str(root / 'fleet_control/server') + os.pathsep + env.get('PYTHONPATH', '')
    env_g = dict(env)                                    # environment of the Gazebo/RMF side only
    if not a.no_shim: env_g['LD_PRELOAD'] = str(SHIM)
    (d / 'mode.json').write_text(json.dumps({'shim': not a.no_shim, 'shim_path': str(SHIM), 'domain': os.environ['ROS_DOMAIN_ID']}))
    gp = yaml.safe_load((HERE / 'gate_r7.params.yaml').read_text()); gp['stall_detector_node']['ros__parameters']['epoch_state_file'] = str(d / 'gate_epoch_state.json')
    (d / 'gate.params.yaml').write_text(yaml.safe_dump(gp))
    agent_args = [sys.executable, '-m', 'limo_robot_agent.agent_node', '--ros-args', '-p', f'server_url:={info["url"]}', '-p', f'token_file:={d}/tokens/agent-TEST-REC.token', '-p', 'robot_id:=TEST-REC', '-p', 'mode:=sim', '-p', 'simulated:=true',
                  '-p', 'allow_missions:=false', '-p', 'use_sim_time:=true', '-p', 'slam_sim_enabled:=true', '-p', f'slam_root:={d}/slam', '-p', f'state_dir:={d}/agent-state', '-p', 'period_s:=0.3', '-p', 'recording_enabled:=true',
                  '-p', f'recording_root:={d}/recordings', '-p', f'recorder_script:={root}/capstone_ws/src/limo_capstone/scripts/run_recorder.py', '-p', f'verifier_script:={root}/fleet_control/scripts/verify_bag_copy.py']
    sim = subprocess.Popen(['ros2', 'launch', str(HERE / 'sensor_only.launch.py'), 'start_explore:=false', 'spawn_x:=10.09', 'spawn_y:=-6.98', 'spawn_yaw:=0.0', f'gate_params:={d}/gate.params.yaml'], env=env_g, stdout=(d / 'sim.log').open('wb'), stderr=subprocess.STDOUT)
    bms = subprocess.Popen(['ros2', 'run', 'rmf_building_map_tools', 'building_map_server', str(BUILDING)], env=env_g, stdout=(d / 'building_map_server.log').open('wb'), stderr=subprocess.STDOUT)
    agent = subprocess.Popen(agent_args, env=env, stdout=(d / 'agent.log').open('wb'), stderr=subprocess.STDOUT)
    stop_snap = threading.Event()

    def snapshots():
        n = 0
        while not stop_snap.is_set():
            time.sleep(15); n += 1
            with (d / f'graph-{n:02d}.log').open('w') as f:
                f.write(f'# t+{15 * n}s\n')
                for c in (['ros2', 'topic', 'list', '-t'], ['ros2', 'topic', 'info', '/map', '--verbose'], ['ros2', 'topic', 'info', '/rmf/building_map', '--verbose']):
                    try: r = subprocess.run(c, env=env, capture_output=True, text=True, timeout=20); f.write('COMMAND ' + ' '.join(c) + '\n' + r.stdout + r.stderr + '\n')
                    except Exception as e: f.write(type(e).__name__ + '\n')
    threading.Thread(target=snapshots, daemon=True).start()
    rc = 1
    try:
        out = subprocess.run(['node', str(HERE / 'web_e2e.cjs'), str(d / 'info.json')], env=env, text=True, capture_output=True, timeout=240)
        (d / 'browser.log').write_text(out.stdout + out.stderr); print(out.stdout + out.stderr, flush=True); rc = out.returncode
        print('browser_exit:', rc, flush=True)
        v = subprocess.run([sys.executable, str(HERE / 'verify_bag.py'), str(d)], env=env, text=True, capture_output=True, timeout=300)
        (d / 'verify.log').write_text(v.stdout + v.stderr); print(v.stdout + v.stderr, flush=True); print('verify_exit:', v.returncode, flush=True)
        rc = rc or v.returncode
    finally:
        stop_snap.set()
        if agent.poll() is None:
            cf = Path(f'/proc/{agent.pid}/task/{agent.pid}/children')
            if cf.exists():
                for pid in cf.read_text().split():
                    try:
                        cmd = Path(f'/proc/{pid}/cmdline').read_bytes()
                        if b'run_recorder.py' in cmd and str(d / 'recordings').encode() in cmd: os.kill(int(pid), signal.SIGINT)
                        elif b'ros2' in cmd and b'slam_toolbox' in cmd and os.getpgid(int(pid)) == int(pid): os.killpg(int(pid), signal.SIGINT)
                    except (FileNotFoundError, ProcessLookupError): pass
            agent.send_signal(signal.SIGINT)
        for name, p in (('agent', agent), ('building_map_server', bms), ('sim', sim)):
            if p.poll() is None and name != 'agent': p.send_signal(signal.SIGINT)
            if name == 'sim': time.sleep(3)
            try: p.wait(timeout=25)
            except subprocess.TimeoutExpired:       # a shell started with '&' makes children ignore SIGINT; these pids are this harness's own children
                p.terminate()
                try: p.wait(timeout=25)
                except subprocess.TimeoutExpired: print(name, 'did not exit on SIGINT/SIGTERM; not force killed (test-owned pid', p.pid, ')')
        srv.stop_evt.set(); registry.close()
    print('evidence:', d, 'exit:', rc); return rc


if __name__ == '__main__': sys.exit(main())
