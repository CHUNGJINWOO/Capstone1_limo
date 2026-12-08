#!/usr/bin/env python3
"""OFFLINE end-to-end registration test of the REAL-MAP read-only profile (no real LIMO, no Gazebo, no production server):
isolated Mission Manager (port 18390, temp data/tokens) + simulated robot "ROBOT_USER" (mock Nav2 + Agent, allow_missions=false, ROS domain 152)
on the REAL saved map_002 + Open-RMF (domain 151) + limo_rmf_real.real_adapter (viewer token).

usage: source /opt/ros/humble/setup.bash && source ~/rmf_isolated/env.sh && python3 tools/offline_registration_test.py
It reuses the helper module of the existing RMF tests (read-only import from the fleet_rmf worktree)."""
import json, math, os, shutil, subprocess, sys, time

TOOLS = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(TOOLS)
REPO_ROOT = os.path.dirname(os.path.dirname(ROOT))
FLEET_DIR = os.environ.get('FLEET_CONTROL_DIR', os.path.join(REPO_ROOT, 'fleet_control'))
ADAPTER = os.environ.get('RMF_ADAPTER_DIR', os.path.join(FLEET_DIR, 'rmf_adapter'))
MAP002 = os.environ.get('REAL_MAP_YAML', os.path.expanduser('~/.local/share/robot-sim-projects/limo_field_20261113/results/maps_run010/map_002.yaml'))
GAZEBO_MAP = os.environ.get('GAZEBO_MAP_YAML', os.path.join(FLEET_DIR, 'maps', 'limo_sim_map.yaml'))
CFG_PATH = os.path.join(ROOT, 'config', 'fleet_real.json')
os.environ.update(RMF_TEST_PORT='18390', RMF_TEST_WS_PORT='18391', FLEET_MOCK_MAP_YAML=MAP002)
sys.path.insert(0, os.path.join(ADAPTER, 'tests')); sys.path.insert(0, ADAPTER); sys.path.insert(0, ROOT)
from rmf_env import *                                   # noqa: E402  (T, SEC, BASE, WS_PORT, ENV_RMF, ENV_ROBOT, spawn, kill, check, say, section, wait, http, tok ...)
import rclpy                                            # noqa: E402
from rmf_client import RmfClient                        # noqa: E402
from ws_sink import WsSink                              # noqa: E402

CFG = json.load(open(CFG_PATH))
ADAPTER_ENV = dict(ENV_RMF, PYTHONPATH=f'{RMF}:{ROOT}')


def start_mock(map_yaml, x, y, yaw=0.0):
    spawn('mock', f'exec python3 -m limo_robot_agent.mock_robot_node --ros-args -p map_yaml:={map_yaml} -p speed_mps:=0.6 -p start_x:={x} -p start_y:={y} -p start_yaw:={yaw} -p goal_log:={T}/mock_goals.jsonl', ENV_ROBOT)
    time.sleep(2)
    spawn('agent', f'exec python3 -m limo_robot_agent.agent_node --ros-args -p server_url:={BASE} -p token_file:={SEC}/agent-ROBOT_USER.token -p robot_id:=ROBOT_USER -p mode:=mock -p simulated:=true -p allow_missions:=false -p state_dir:={T}/agent_state', ENV_ROBOT)


def start_real_adapter():
    spawn('adapter', f'exec python3 -u -m limo_rmf_real.real_adapter --config {CFG_PATH} --server-url {BASE} --token-file {SEC}/viewer.token --state-dir {T}/adapter_state --rmf-api-uri ws://127.0.0.1:{WS_PORT}', ADAPTER_ENV, True)


def confirm(note='offline test', checked=True):
    """operator step (tools/confirm_localization.py) with the viewer token; returns (rc, output)"""
    cmd = [sys.executable, os.path.join(TOOLS, 'confirm_localization.py'), '--config', CFG_PATH, '--server-url', BASE, '--token-file', f'{SEC}/viewer.token',
           '--state-dir', f'{T}/adapter_state', '--note', note] + (['--i-checked-rviz'] if checked else [])
    r = subprocess.run(cmd, env={**os.environ, **ADAPTER_ENV}, capture_output=True, text=True, timeout=60)
    return r.returncode, (r.stdout + r.stderr).strip()


def make_altered_map():
    """copy of map_002 with ONE free cell turned into a wall: identical size/resolution/origin (= identical metadata), different content"""
    d = os.path.join(T, 'altered_map'); os.makedirs(d, exist_ok=True)
    src = os.path.dirname(MAP002); b = bytearray(open(os.path.join(src, 'map_002.pgm'), 'rb').read()); n = 313 * 224; off = len(b) - n
    centre = off + 112 * 313 + 156
    i = next(k for k in range(centre, len(b)) if b[k] >= 250); b[i] = 0
    open(os.path.join(d, 'map_002.pgm'), 'wb').write(bytes(b)); shutil.copy(MAP002, os.path.join(d, 'map_002.yaml'))
    return os.path.join(d, 'map_002.yaml')


def adapter_log(): return open(os.path.join(T, 'adapter.log')).read() if os.path.exists(os.path.join(T, 'adapter.log')) else ''


def rob_pose():
    p = ((robot() or {}).get('state') or {}).get('pose') or {}; return (p.get('x'), p.get('y')) if p.get('status') == 'OK' else None


def sink_fleet(sink, name='ROBOT_USER'):
    """latest RMF fleet_state_update robot entry as RMF's API JSON sees it"""
    with sink.lock: msgs = list(sink.msgs)
    for _, m in reversed(msgs):
        if m.get('type') == 'fleet_state_update':
            r = ((m.get('data') or {}).get('robots') or {}).get(name)
            if r: return r
    return None


def main():
    os.environ.update(ROS_DOMAIN_ID=ENV_RMF['ROS_DOMAIN_ID'], ROS_LOCALHOST_ONLY='1')
    rclpy.init(); sink = WsSink(WS_PORT, os.path.join(T, 'rmf_ws.jsonl'))
    try:
        section('0. isolated Mission Manager + RMF base')
        init_server(); check('isolated Mission Manager starts', start_server(offline_after=4), f'port {PORT}, temp data {DATA}')
        start_rmf_base(); time.sleep(3); cl = RmfClient(); time.sleep(1)

        section('1. NEGATIVE: robot localized in ANOTHER map frame (Gazebo map) must NOT be registered')
        start_mock(GAZEBO_MAP, 0.0, 0.0)
        check('mock robot online (other frame)', wait(lambda: (robot() or {}).get('online'), 25))
        start_real_adapter(); time.sleep(20)
        lg = adapter_log()
        check('frame guard blocks because the live map is a DIFFERENT map (not merely "no map yet")', any(s in lg for s in ('frame guard: meta: size', 'frame guard: meta: origin', 'frame guard: meta: resolution')), [l for l in lg.splitlines() if 'frame guard' in l][-1:])
        check('adapter did NOT register the robot', 'registered' not in lg.replace('not registering', '') and cl.robot('ROBOT_USER') is None and sink_fleet(sink) is None)
        kill('adapter'); kill('mock'); kill('agent'); time.sleep(2)

        section('1b. SAME METADATA, DIFFERENT CONTENT (one wall cell added): must be blocked, even though size/res/origin are identical')
        altered = make_altered_map(); start_mock(altered, 0.0, 0.0)
        check('mock robot online (altered map_002)', wait(lambda: (robot() or {}).get('online') and rob_pose(), 25), str(rob_pose()))
        wait(lambda: ((http('GET', '/api/v1/robots/ROBOT_USER/map.json', tok('viewer'))[1] or {}).get('meta') or {}).get('width') == 313, 30)
        am = (http('GET', '/api/v1/robots/ROBOT_USER/map.json', tok('viewer'))[1] or {}).get('meta', {})
        check('altered map has the SAME metadata as map_002 (meta check alone would pass)', (am.get('width'), am.get('height')) == (313, 224) and abs(am.get('resolution', 0) - 0.05) < 1e-6 and abs(am.get('origin_x', 9) + 2.27) < 0.03, str((am.get('width'), am.get('height'))))
        os.makedirs(f'{T}/adapter_state', exist_ok=True); rc0, out0 = confirm()
        check('confirm_localization REFUSES the altered map (content hash differs)', rc0 == 3 and 'CONTENT differs' in out0, out0[:140])
        start_real_adapter(); time.sleep(15); lg = adapter_log()
        check('adapter blocks on map CONTENT difference', 'CONTENT differs' in lg, [l for l in lg.splitlines() if 'CONTENT' in l][-1:])
        check('adapter did NOT register the robot (same metadata, different content)', 'registered; start waypoint' not in lg and cl.robot('ROBOT_USER') is None and sink_fleet(sink) is None)
        kill('adapter'); kill('mock'); kill('agent'); time.sleep(2)

        section('2. POSITIVE: robot localized on the saved map_002, start pose (0,0) = recorded real start')
        start_mock(MAP002, 0.0, 0.0)
        check('mock robot online on map_002', wait(lambda: (robot() or {}).get('online') and rob_pose(), 25), str(rob_pose()))
        wait(lambda: ((http('GET', '/api/v1/robots/ROBOT_USER/map.json', tok('viewer'))[1] or {}).get('meta') or {}).get('width') == 313, 30)
        mm = (http('GET', '/api/v1/robots/ROBOT_USER/map.json', tok('viewer'))[1] or {}).get('meta', {})
        check('Mission Manager map meta == saved map_002', abs(mm.get('resolution', 0) - 0.05) < 1e-6 and (mm.get('width'), mm.get('height')) == (313, 224) and abs(mm.get('origin_x', 9) + 2.27) < 0.03 and abs(mm.get('origin_y', 9) + 7.6) < 0.03,
              f"{mm.get('width')}x{mm.get('height')} res {mm.get('resolution')} origin ({mm.get('origin_x')},{mm.get('origin_y')})")
        start_real_adapter(); wait(lambda: 'no localization confirmation' in adapter_log(), 45); lg = adapter_log()   # stored map refreshes after the Agent re-uploads
        check('identical metadata AND content but NO operator confirmation: not registered', 'no localization confirmation' in lg and 'registered; start waypoint' not in lg and cl.robot('ROBOT_USER') is None, [l for l in lg.splitlines() if 'waiting' in l][-1:])
        rc1, out1 = confirm(checked=False)
        check('confirm_localization refuses without --i-checked-rviz', rc1 == 2, out1[:100])
        rc2, out2 = confirm('offline test: simulated RViz check at the recorded start pose')
        check('operator confirmation recorded (meta + content + free-cell pose + agent boot id verified)', rc2 == 0 and out2.startswith('CONFIRMED'), out2[:150])
        reg = wait(lambda: 'registered; start waypoint index' in adapter_log(), 40); time.sleep(3)
        check('adapter process is still alive after registration (no RMF C++ abort)', 'terminate called' not in adapter_log() and PROCS['adapter'].poll() is None)
        check('adapter registers the robot on the real-map graph', reg, [l for l in adapter_log().splitlines() if 'registered' in l][-1:])
        check('frame guard OK is logged', 'frame guard OK' in adapter_log())
        check('runtime charger placeholder := the robot\'s RMF start waypoint', 'charger placeholder := wp_' in adapter_log(), [l for l in adapter_log().splitlines() if 'placeholder' in l][-1:])
        time.sleep(4)
        r = wait(lambda: cl.robot('ROBOT_USER'), 15)
        check('RMF fleet_states lists robot "ROBOT_USER"', bool(r))
        if r:
            d = math.hypot(r.location.x - rob_pose()[0], r.location.y - rob_pose()[1])
            check('RMF shows the robot position == real map pose (identity transform)', d < 0.15, f'RMF ({r.location.x:.2f},{r.location.y:.2f}) vs map pose {rob_pose()} d={d:.3f} m, level "{r.location.level_name}"')
        js = wait(lambda: sink_fleet(sink), 10)
        check('RMF API JSON robot entry present on map "real_map002"', bool(js) and (js.get('location') or {}).get('map') == 'real_map002', str((js or {}).get('location')))
        time.sleep(15)
        lg = adapter_log(); n_req, n_ref = lg.count('RMF path:'), lg.count('follow_path refused')
        check('responsive wait disabled for the observation-only robot', 'responsive wait disabled' in lg)
        first_n = n_req
        check('at most ONE startup path request reached the adapter (was: one every 10 s) and it was refused', n_req <= 1 and n_req == n_ref, f'{n_req} path requests, {n_ref} refusals')
        st_seen = {(m['data']['robots'].get('ROBOT_USER') or {}).get('status') for _, m in list(sink.msgs) if m.get('type') == 'fleet_state_update' and 'robots' in (m.get('data') or {})}
        check("RMF robot status is 'idle' (not 'error') while observed", 'error' not in st_seen and 'idle' in st_seen, str(sorted(s for s in st_seen if s)))
        logs = [json.dumps(m) for _, m in list(sink.msgs) if m.get('type') == 'fleet_log_update']
        check('RMF fleet log carries the OBSERVATION-ONLY notice (not hidden)', any('OBSERVATION-ONLY' in x for x in logs), f'{len(logs)} fleet_log_update messages')
        n0 = len(sink.msgs); time.sleep(8)
        check('RMF state updates keep flowing', len(sink.msgs) > n0 + 2, f'+{len(sink.msgs) - n0} messages in 8 s')

        section('3. READ-ONLY protection')
        st, body = http('POST', '/api/v1/missions', tok('viewer'), {'robot_id': 'ROBOT_USER', 'type': 'navigate_to_pose', 'goal': {'x': 1.0, 'y': -0.5, 'yaw': 0.0}, 'idempotency_key': 'ro-test-1'})
        check('Mission Manager rejects mission creation with the adapter token (viewer)', st in (401, 403), f'HTTP {st}')
        resp = cl.dispatch_patrol([CFG['waypoints'][3]['name']])
        tid = ((resp or {}).get('state') or {}).get('booking', {}).get('id') if isinstance(resp, dict) else None
        time.sleep(6)
        ds = cl.dispatch_state(tid) if tid else None
        say(f'   RMF dispatch response: {str(resp)[:200]}')
        errs = [] if ds is None else [str(e) for e in getattr(ds, 'errors', [])]
        say(f'   dispatch errors: {errs[:2]}')
        check('RMF patrol request is rejected by the read-only fleet (FAILED_TO_ASSIGN=4, reason mentions read-only)', ds is not None and int(ds.status) == 4 and any('read-only' in e for e in errs), f'dispatch status {None if ds is None else ds.status}')
        check('no mission exists in the Mission Manager', len(missions()) == 0, f'{len(missions())} missions')
        check('no goal reached the (mock) Nav2', not os.path.exists(os.path.join(T, 'mock_goals.jsonl')) or open(os.path.join(T, 'mock_goals.jsonl')).read().strip() == '')
        rb = robot() or {}
        check('no control lease held', not (rb.get('lock') or rb.get('control_lease')) , str({k: rb.get(k) for k in ('lock', 'control_lease') if k in rb}))
        check('Robot Agent reports missions_enabled = False', ((rb.get('agent') or {}).get('missions_enabled')) is False, str((rb.get('agent') or {}).get('missions_enabled')))

        section('4. connection loss -> OFFLINE, recovery -> resync at a NEW pose')
        kill('agent'); kill('mock')
        off = wait(lambda: (sink_fleet(sink) or {}).get('status') == 'offline', 30)
        check('RMF robot status becomes offline after the robot disconnects', bool(off), f"status {(sink_fleet(sink) or {}).get('status')}")
        start_mock(MAP002, 3.55, -0.02, 0.0)
        blocked = wait(lambda: 'previous Agent boot' in adapter_log(), 40)
        check('after an Agent/robot restart the old confirmation is rejected (bound to the previous boot_id)', bool(blocked), [l for l in adapter_log().splitlines() if 'previous Agent boot' in l][-1:])
        check('RMF does not track the robot while unconfirmed (status stays offline)', (sink_fleet(sink) or {}).get('status') == 'offline', str((sink_fleet(sink) or {}).get('status')))
        rc3, out3 = confirm('offline test: re-confirm after restart at the new pose')
        check('operator re-confirms localization after the restart', rc3 == 0, out3[:120])
        back = wait(lambda: (sink_fleet(sink) or {}).get('status') not in (None, 'offline', 'error'), 40)
        check('RMF status recovers after reconnect', bool(back), f"status {(sink_fleet(sink) or {}).get('status')}")
        time.sleep(4)
        r2 = cl.robot('ROBOT_USER'); p2 = rob_pose()
        check('RMF position resynced to the new pose', bool(r2 and p2) and math.hypot(r2.location.x - p2[0], r2.location.y - p2[1]) < 0.2,
              f'RMF {None if not r2 else (round(r2.location.x, 2), round(r2.location.y, 2))} vs pose {p2}')
        time.sleep(20)
        lg = adapter_log(); n_req, n_ref = lg.count('RMF path:'), lg.count('follow_path refused')
        say(f"   INFO after resync: RMF status '{(sink_fleet(sink) or {}).get('status')}' total path requests {n_req}, refusals {n_ref}")
        check('no further RMF path request after the startup one, outage and resync included', n_req <= 1 and n_req == n_ref, f'{n_req} requests / {n_ref} refusals')
        check("RMF status after resync is 'idle'", (sink_fleet(sink) or {}).get('status') == 'idle', str((sink_fleet(sink) or {}).get('status')))
        check('still no mission and no goal after the whole run', len(missions()) == 0 and (not os.path.exists(os.path.join(T, 'mock_goals.jsonl')) or open(os.path.join(T, 'mock_goals.jsonl')).read().strip() == ''))
    finally:
        failed = [n for n, ok in RES if not ok]
        say(f'RESULT: {len(RES) - len(failed)}/{len(RES)} checks passed' + (f'; FAILED: {failed}' if failed else ''))
        say(f'logs in {T}')
        for n in list(PROCS): kill(n)
        sink.close()
        try: rclpy.shutdown()
        except Exception: pass
    os._exit(0 if not failed else 1)


if __name__ == '__main__':
    main()
