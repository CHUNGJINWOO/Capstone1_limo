"""[Open-RMF 격리 시험 2차] 1차(rmf_side.py)에 완료·취소 뒤 20 s 동안 새 임무·이동 없음과 취소 뒤 다음 작업 실행 확인을 더했다.

실제 RMF core(traffic schedule·task dispatcher) + 기존 LIMO fleet adapter(MissionRunner) + RMF 작업 API.
사용(ROS·rmf env를 source한 격리 namespace 안): rmf_side.py <V4 복사본> <작업 폴더> <모의 지도 yaml>
로봇·Agent·Nav2는 mock_side.py의 모의다. 통과해도 '모의 로봇을 사용한 Open-RMF 통합' 확인일 뿐이다.

확인: ① RMF 작업 1건이 배정 → 어댑터 → Fleet 임무 → 게이트 승인·모의 이동 → RMF 완료. ② 실행 중 취소한 작업의 임무가 CANCELED로
확인되고, 취소 뒤 새 Fleet 임무가 생기지 않는다. 응답 없음·프로세스 미기동은 FAIL.
"""
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

snap, work, map_yaml = (Path(a).resolve() for a in sys.argv[1:4])
fc = snap / 'candidate/fleet_control'
sys.path[:0] = [str(fc / 'rmf_adapter'), str(fc / 'rmf_adapter/tests')]
from limo_rmf_adapter.coords import Transform                    # noqa: E402
from limo_rmf_adapter.mission_client import MissionClient        # noqa: E402
from ws_sink import WsSink                                       # noqa: E402

WS_PORT, LIMIT_S = 18392, 200.0
T0 = time.time()
CHECKS, PROCS, RECORD = [], {}, {'tasks': []}


def say(text):
    print(f'{time.time() - T0:6.1f}s {text}', flush=True)


def check(name, ok, detail=''):
    CHECKS.append((name, bool(ok), str(detail)[:300]))
    say(f"[{'PASS' if ok else 'FAIL'}] {name} {str(detail)[:300]}")
    return bool(ok)


def wait(fn, timeout, step=0.3):
    end = time.time() + timeout
    while time.time() < end:
        try:
            value = fn()
        except Exception as e:                                   # noqa: BLE001 — 일시 오류는 다시 시도, 시간 초과면 실패
            value, last = None, e
        if value:
            return value
        time.sleep(step)
    return None


def spawn(name, argv, env=None):
    log = open(work / (name + '.log'), 'a')
    PROCS[name] = subprocess.Popen(argv, stdout=log, stderr=subprocess.STDOUT, start_new_session=True, cwd=work, env=env)
    say(f'started {name} pid={PROCS[name].pid}: {" ".join(argv[:4])}')


def cleanup():
    for name, process in list(PROCS.items())[::-1]:
        if process.poll() is None:
            try:
                os.killpg(process.pid, signal.SIGINT); process.wait(6)
            except Exception:                                    # noqa: BLE001
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except Exception:                                # noqa: BLE001
                    pass


def finish(code):
    (work / 'rmf_result.json').write_text(json.dumps({'checks': CHECKS, **RECORD}, ensure_ascii=False, indent=1))
    failed = [c for c in CHECKS if not c[1]]
    say(f'RESULT {"PASS" if CHECKS and not failed and code == 0 else "FAIL"} checks={len(CHECKS)} failed={len(failed)} (모의 로봇을 사용한 Open-RMF 시험)')
    cleanup()
    sys.stdout.flush()
    os._exit(code if code else (1 if failed or not CHECKS else 0))


def run():
    ready = json.loads((work / 'ready.json').read_text())
    # ---- 시작 전 확인 ----
    for package in ('rmf_traffic_ros2', 'rmf_task_ros2'):
        r = subprocess.run(['ros2', 'pkg', 'prefix', package], capture_output=True, text=True, timeout=20)
        if not check(f'preflight: package {package}', r.returncode == 0, r.stdout.strip() or r.stderr.strip()):
            finish(2)
    cfg = json.load(open(fc / 'rmf_adapter/config/fleet.json'))
    cfg.update(mission_robot_id=ready['robot_id'], central_map={'map_id': ready['map_id'], 'map_version': ready['map_version']},
               nav2_map_yaml=str(map_yaml))                      # RMF level 'L1'·nav graph와 Fleet의 실시간 지도 ID는 서로 다른 값이다
    config = work / 'fleet.rmf-test.json'
    config.write_text(json.dumps(cfg, indent=1))
    RECORD['map_binding'] = {'rmf_level': cfg['map_name'], 'fleet_live_map': [ready['map_id'], ready['map_version']],
                             'nav_graph_waypoints': len(cfg['waypoints']), 'mock_map_data': map_yaml.name}
    env = dict(os.environ, PYTHONPATH=str(fc / 'rmf_adapter') + ':' + os.environ.get('PYTHONPATH', ''))
    dry = subprocess.run([sys.executable, '-B', '-m', 'limo_rmf_adapter.adapter_node', '--config', str(config), '--server-url', ready['url'],
                          '--token-file', ready['rmf_token_file'], '--state-dir', str(work / 'dry'), '--dry-graph'],
                         capture_output=True, text=True, timeout=30, env=env)
    if not check('preflight: adapter builds the nav graph', dry.returncode == 0, (dry.stdout + dry.stderr).strip()[-200:]):
        finish(2)
    admin = MissionClient(ready['url'], ready['admin_token_file'])
    lease = admin._req('POST', f"/robots/{ready['robot_id']}/lock", {'action': 'acquire', 'assign_rmf': True, 'ttl_s': 300})[1]
    if not check('admin assigned the control lease to the RMF principal', lease.get('owner') == 'rmf-R', lease.get('owner')):
        finish(2)
    transform = Transform.from_config(cfg['transform_rmf_from_nav2'])
    nav = {w['name']: transform.rmf_to_nav2(*w['rmf'])[:2] for w in cfg['waypoints']}
    robot = ready['robot_id']
    missions = lambda: admin.list_missions(robot, limit=200)
    pose = lambda: ((admin.get_robot(robot).get('state') or {}).get('pose') or {})
    # ---- RMF core ----
    sink = WsSink(WS_PORT, str(work / 'rmf_api_stream.jsonl'))
    spawn('schedule', ['ros2', 'run', 'rmf_traffic_ros2', 'rmf_traffic_schedule'])
    spawn('dispatcher', ['ros2', 'run', 'rmf_task_ros2', 'rmf_task_dispatcher', '--ros-args', '-p', 'use_unique_hex_string_with_task_id:=false'])

    def nodes():
        out = subprocess.run(['ros2', 'node', 'list', '--no-daemon', '--spin-time', '2'], capture_output=True, text=True, timeout=15).stdout
        return out if 'rmf_traffic_schedule_node' in out and 'rmf_dispatcher_node' in out else None
    seen = wait(nodes, 30, 0.5)
    if not check('RMF core nodes discovered (schedule, dispatcher)', seen, (seen or 'not discovered').replace('\n', ' ')):
        finish(3)
    import rclpy
    from rmf_client import RmfClient
    rclpy.init()
    client = RmfClient()
    spawn('adapter', [sys.executable, '-u', '-B', '-m', 'limo_rmf_adapter.adapter_node', '--config', str(config), '--server-url', ready['url'],
                      '--token-file', ready['rmf_token_file'], '--state-dir', str(work / 'adapter_state'),
                      '--rmf-api-uri', f'ws://127.0.0.1:{WS_PORT}'], env)
    registered = wait(lambda: client.robot(cfg['robot_name']), 45)
    if not check('fleet adapter registered the robot in RMF core', registered,
                 '' if registered is None else f'rmf=({registered.location.x:.2f},{registered.location.y:.2f}) level={registered.location.level_name}'):
        finish(3)

    def dispatch(place):
        reply = client.dispatch_patrol([place])
        task = ((reply or {}).get('state') or {}).get('booking', {}).get('id')
        check(f'RMF accepted a patrol task to {place}', task, str(reply)[:160])
        return task

    def created_after(before):
        return [m for m in missions() if m['mission_id'] not in before]

    def quiet(label, known, seconds=20.0):
        """known(그 시점의 임무 ID) 밖의 새 임무가 없고 모의 로봇이 움직이지 않는지 계속 본다."""
        start = pose(); extra, moved, end = [], 0.0, time.time() + seconds
        while time.time() < end:
            extra = created_after(known); now = pose()
            moved = max(moved, math.hypot(now['x'] - start['x'], now['y'] - start['y']))
            if extra or moved > 0.02:
                break
            time.sleep(0.3)
        check(f'{label}: no new mission for {seconds:.0f} s', not extra, [(m['mission_id'], m['status'], m['goal']) for m in extra])
        check(f'{label}: mock robot did not move for {seconds:.0f} s', moved <= 0.02, f'max displacement {moved:.3f} m')
    check('the adapter reported that RMF responsive wait is disabled', wait(lambda: 'responsive wait disabled' in (work / 'adapter.log').read_text(), 10))
    # ---- 1. 완료 ----
    before = {m['mission_id'] for m in missions()}
    task = dispatch('wp_b')
    if not task:
        finish(4)
    assigned = wait(lambda: (lambda d: d if d and d.assignment.is_assigned else None)(client.dispatch_state(task)), 25)
    check('RMF core assigned the task to this fleet robot', assigned and assigned.assignment.fleet_name == cfg['fleet_name']
          and assigned.assignment.expected_robot_name == cfg['robot_name'], '' if not assigned else
          f'{assigned.assignment.fleet_name}/{assigned.assignment.expected_robot_name}')
    done = wait(lambda: sink.status(task) == 'completed', 60)
    new = created_after(before)
    check('RMF task completed (RMF core task state)', done, f'status={sink.status(task)}')
    check('missions came from the RMF principal and succeeded after the gate result', new and all(
        m['created_by'] == 'rmf-R' and m['status'] == 'SUCCEEDED' and str(m.get('idempotency_key', '')).startswith('rmf:') for m in new),
        [(m['mission_id'], m['status'], m['created_by']) for m in new])
    p = pose()
    check('mock robot is at wp_b in the Nav2 frame', p.get('x') is not None and math.hypot(p['x'] - nav['wp_b'][0], p['y'] - nav['wp_b'][1]) < 0.2,
          (round(p.get('x', 0), 2), round(p.get('y', 0), 2)))
    RECORD['tasks'].append({'task_id': task, 'missions': [m['mission_id'] for m in new], 'rmf_status': sink.status(task)})
    check('the first task (one lane to wp_b) produced exactly one mission, at wp_b', len(new) == 1 and math.hypot(
        new[0]['goal']['x'] - nav['wp_b'][0], new[0]['goal']['y'] - nav['wp_b'][1]) < 0.05, [(m['mission_id'], m['goal']) for m in new])
    quiet('after completion', {m['mission_id'] for m in missions()})
    # ---- 2. 실행 중 취소 ----
    before = {m['mission_id'] for m in missions()}
    task = dispatch('wp_e')
    if not task:
        finish(4)
    running = wait(lambda: next((m for m in created_after(before) if m['status'] == 'EXECUTING'), None), 40, 0.2)
    if not check('a mission of the second task is executing before the cancel', running, running and running['mission_id']):
        finish(4)
    time.sleep(1.0)
    at_cancel = {m['mission_id'] for m in missions()}                    # 취소 요청 시점까지의 임무
    reply = client.cancel(task)
    check('RMF accepted the cancel request', reply and reply.get('success') is True, str(reply)[:160])
    canceled = wait(lambda: admin.get_mission(running['mission_id'])['status'] == 'CANCELED', 25)
    view = admin.get_mission(running['mission_id'])
    check('that mission ended CANCELED after the robot-side result', canceled, view['status'])
    commands = [(c['type'], c['status']) for c in view.get('commands') or []]
    check('a cancel command was completed by the mock robot side', ('cancel_mission', 'SUCCEEDED') in commands, commands)
    check('RMF task status is canceled', wait(lambda: sink.status(task) == 'canceled', 20), f'status={sink.status(task)}')
    quiet('after cancel (everything since the cancel request counts)', at_cancel)
    new = created_after(before)
    p2 = pose()
    check('mock robot stays stopped short of wp_e', math.hypot(p2['x'] - nav['wp_e'][0], p2['y'] - nav['wp_e'][1]) > 0.5, (round(p2['x'], 2), round(p2['y'], 2)))
    RECORD['tasks'].append({'task_id': task, 'missions': [m['mission_id'] for m in new], 'rmf_status': sink.status(task)})
    # ---- 3. 취소 뒤의 다음 정상 작업 ----
    before = {m['mission_id'] for m in missions()}
    task = dispatch('wp_c')
    if not task:
        finish(4)
    done = wait(lambda: sink.status(task) == 'completed', 60)
    new = created_after(before)
    check('the next task after the cancel completes', done, f'status={sink.status(task)}')
    check('its missions succeeded', new and all(m['status'] == 'SUCCEEDED' and m['created_by'] == 'rmf-R' for m in new),
          [(m['mission_id'], m['status']) for m in new])
    p = pose()
    check('mock robot is at wp_c', math.hypot(p['x'] - nav['wp_c'][0], p['y'] - nav['wp_c'][1]) < 0.2, (round(p['x'], 2), round(p['y'], 2)))
    RECORD['tasks'].append({'task_id': task, 'missions': [m['mission_id'] for m in new], 'rmf_status': sink.status(task)})
    alive = {name: process.poll() is None for name, process in PROCS.items()}
    check('RMF core and adapter processes stayed alive until the end', len(alive) == 3 and all(alive.values()), alive)
    finish(0)


def main():
    timer = threading.Timer(LIMIT_S, lambda: (check('overall time limit', False, f'{LIMIT_S} s'), finish(3)))
    timer.daemon = True
    timer.start()
    try:
        run()
    except Exception as e:                                       # noqa: BLE001
        import traceback
        traceback.print_exc()
        check('test run aborted by an exception', False, f'{type(e).__name__}: {e}')
        finish(5)


if __name__ == '__main__':
    main()
