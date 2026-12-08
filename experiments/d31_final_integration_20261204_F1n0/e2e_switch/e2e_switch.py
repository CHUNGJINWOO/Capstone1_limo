#!/usr/bin/env python3
"""[Claude-03 12-04] 격리 종단: **통합 서버 하나**로 맵핑 → 저장·자동 등록 → NAV(저장 지도) → 서버 재시작 → 다시 맵핑.

로봇 쪽은 12-02·12-03 에 LIMO 로 배포한 묶음의 노트북 사본(맵핑=afternoon_1202_1530 / bundle4 Agent, NAV=nav_1202_2115 / bundle5 Agent)의
런치·안전 계층·Agent 를 그대로 쓴다(LIMO 디스크와의 대조는 별도). 2D 모의 환경이며 실차·Gazebo 가 아니다. 출력은 /cmd_vel_locked(모형 바퀴)만.
도우미는 D28 web/tests/e2e_nav5.py 앞부분을 읽어 쓴다(원본 불변). 토큰 값은 출력하지 않는다. 사용: e2e_switch.py <결과 폴더>
학습 메모: '모드 전환'은 서버가 아니라 로봇 쪽 스택·Agent 를 바꾸는 일이다. 서버 PID 가 끝까지 같은지로 재시작이 없었음을 확인한다.
"""
import json, math, os, signal, subprocess, sys, threading, time, urllib.error, urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent; D31 = HERE.parent; ROOT = D31.parents[1]
D28 = ROOT / 'experiments/d28_light_onboard_20261202_L1a0'
MD = D28 / 'deploy/dist/afternoon_1202_1530'; ND = D28 / 'deploy/dist/nav_1202_2115'
APP = D31 / 'app/fleet_control'
helpers = (D28 / 'web/tests/e2e_nav5.py').read_text().split('\ntry:\n    subprocess.run')[0]
__file__ = str(ND / 'web/tests/_virtual.py')
exec(compile(helpers, 'nav5_helpers', 'exec'))
PY = ['python3', '-s', '-u']
SENV = {'PYTHONPATH': f'{APP}/server:{PP}'}
MENV = {'PYTHONPATH': f'{MD}/web/bundle4/agent/limo_robot_agent:{PP}'}
SERVER = PY + ['-m', 'fleet_server', 'serve', '--data-dir', str(TOK / 'data'), '--port', '18521', '--bind', '127.0.0.1',
               '--onboard-profile-switching', '--onboard-locked-mapping', '--onboard-navigation']
SEQ = [0]


def msess(): return api('GET', '/robots/limo/mapping', 'viewer')[1]
def mstate(): return msess().get('state')
def worker(): return (((robot().get('state') or {}).get('mapping_worker')) or {}).get('status')
def profile(): return (robot().get('agent') or {}).get('navigation_profile')


def mapping(action, **kw):
    SEQ[0] += 1
    if action == 'START': wait(lambda: worker() == 'IDLE' and safe_fresh(), 20)
    body = {'action': action, 'epoch': lease(), 'idempotency_key': f's-{action}-{SEQ[0]}', **kw}
    if action != 'START': body.setdefault('session_id', msess().get('session_id'))
    return api('POST', '/robots/limo/mapping', 'operator', body)


WORLD_DIR = [OUT]


def poses():
    return [(float(r[0]), float(r[2]), float(r[3]), float(r[4])) for r in (x.split(',') for x in (WORLD_DIR[-1] / 'world.csv').read_text().splitlines()) if len(r) >= 5 and r[1] == 'POSE']


def truth3():                      # 도우미의 truth3 를 현재 모의 환경 폴더 기준으로 바꾼다
    return poses()[-1][1:]


def saved_map():
    import numpy as np, re
    d = sorted((OUT / 'saved_map_store/bundles').iterdir())[0]
    raw = (d / 'map.pgm').read_bytes(); head = raw.split(None, 4); w, h = int(head[1]), int(head[2])
    y = (d / 'map.yaml').read_text(); res = float(re.search(r'resolution:\s*([\d.]+)', y)[1])
    ox, oy = [float(v) for v in re.search(r'origin:\s*\[(.*?)\]', y)[1].split(',')][:2]
    return np.frombuffer(raw[-w * h:], np.uint8).reshape(h, w), res, ox, oy


def move_robot_to_open_spot(s0):
    """모드 전환 사이에 사람이 로봇을 트인 곳으로 옮기는 것을 흉내 낸다. 저장 지도에서 FREE 이고 모의 환경의 벽·낮은 상자에서 가장
    먼 칸을 골라 모의 환경을 그 자세로 다시 띄운다(시험용 사본의 시작 자세만 바꿈).
    학습 메모: s10 은 맵핑이 낮은 장애물 바로 옆에서 끝나 Nav2 가 진행하지 못했고, s11 은 지도 원점이 UNKNOWN 이었다. 두 결과는 보존한다."""
    sys.path.insert(0, str(OUT / 'snapshot'))
    import mock_world as MW
    img, res, ox, oy = saved_map()
    h, w = img.shape; n = int(0.3 / res); best = None
    c, sn = math.cos(s0[2]), math.sin(s0[2])
    for row in range(n, h - n, 2):
        for col in range(n, w - n, 2):
            if (img[row - n:row + n + 1, col - n:col + n + 1] == 254).all():
                mx, my = ox + (col + 0.5) * res, oy + (h - 1 - row + 0.5) * res
                wx, wy = s0[0] + c * mx - sn * my, s0[1] + sn * mx + c * my
                k = min(MW.clearance(wx, wy), MW.clearance(wx, wy, MW.LOW))
                if best is None or k > best[0]:
                    best = (k, wx, wy)
    stop('world')
    d = OUT / ('world%d' % len(WORLD_DIR)); d.mkdir()
    src = (OUT / 'snapshot/mock_world.py').read_text()
    old = 'self.x, self.y, self.th = 1.0, 1.0, 0.3'
    assert src.count(old) == 1
    (d / 'mock_world_moved.py').write_text(src.replace(old, 'self.x, self.y, self.th = %.3f, %.3f, 0.0' % (best[1], best[2])))
    WORLD_DIR.append(d)
    start('world', PY + [str(d / 'mock_world_moved.py'), str(d)])
    wait(lambda: poses(), 20)
    info['moved_to'] = {'world': [round(best[1], 2), round(best[2], 2)], 'clearance_m': round(float(best[0]), 2)}


def travelled(since):
    p = [x for x in poses() if x[0] >= since]
    return round(sum(math.dist(a[1:3], b[1:3]) for a, b in zip(p, p[1:])), 3)


def in_map(p, s):
    """모의 환경 좌표 p(x,y,yaw)를 SLAM 지도 좌표(원점 = 맵핑 시작 자세 s)로 바꾼다."""
    dx, dy = p[0] - s[0], p[1] - s[1]
    c, sn = math.cos(s[2]), math.sin(s[2])
    return (c * dx + sn * dy, -sn * dx + c * dy, math.atan2(math.sin(p[2] - s[2]), math.cos(p[2] - s[2])))


def keep_until(fn, seconds, step=0.5):
    def probe():
        keep_lease(); return fn()
    return wait(probe, seconds, step)


def clean(stack_key):
    """런치가 남긴 프로세스를 이 격리 PID 공간 안에서만 정리한다."""
    left = []
    for key in (b'/slam_toolbox', b'async_slam', b'/map_server\x00', b'/amcl\x00', b'controller_server', b'planner_server', b'bt_navigator',
                b'behavior_server', b'velocity_smoother', b'collision_monitor', b'lifecycle_manager', b'light_safety_node', b'ekf_node', b'explore_lite'):
        for pid in pids_with(key):
            if pid != os.getpid():
                try: os.kill(pid, signal.SIGTERM); left.append(key.decode(errors='ignore').strip('\x00'))
                except OSError: pass
    time.sleep(3)
    info.setdefault('terminated_leftovers', {})[stack_key] = sorted(set(left))


def startup_latch(tag):
    """배포 묶음은 기동 직후 depth:INVALID_DATA 로 잠기는 일이 있다(g1·s4 에서 관찰). 숨기지 않고 항목으로 남긴 뒤,
    현장 운영자가 하듯 해제를 한 번 하고 전환 흐름을 이어서 본다. 다른 사유의 잠금은 해제하지 않는다."""
    got = wait(lambda: (onboard().get('safety') or {}).get('state') in ('NORMAL', 'LATCHED') and (onboard().get('safety') or {}).get('age_s', 9) < 1.0 and (time.sleep(2) or True), 90, 0.7)
    f = onboard().get('safety') or {}
    check(tag + '_stack_started_without_latch', got and f.get('latched') is False, (f.get('state'), f.get('reason')))
    if f.get('latched') and f.get('reason') == 'depth:INVALID_DATA':
        time.sleep(11); r = reset_cli.call_async(Trigger.Request()); wait(r.done, 5, 0.05)
        info[tag + '_startup_latch_reset'] = r.done() and (r.result().success, r.result().message)


def unlatch(tag):
    """임무를 내기 직전에 depth 사유의 잠금이 생겼으면(s7 에서 관찰) 실패 항목으로 남기고 운영자 해제를 한 번 한다. 다른 사유는 그대로 둔다."""
    f = onboard().get('safety') or {}
    check(tag + '_no_latch_before_mission', f.get('latched') is False, (f.get('state'), f.get('reason')))
    if f.get('latched') and all(x.strip().startswith('depth:') for x in str(f.get('reason')).split(',')):
        time.sleep(11); r = reset_cli.call_async(Trigger.Request()); wait(r.done, 5, 0.05)
        info[tag + '_latch_reset'] = r.done() and (r.result().success, r.result().message)
        wait(safe_fresh, 20, 0.5); keep_lease()


def start_mapping_side(tag):
    start('mstack', ['ros2', 'launch', str(MD / 'launch/light_mapping.launch.py'), 'start_sensors:=false', 'camera:=true', 'icp:=true'])
    start('magent', ['python3', '-u', '-m', 'limo_robot_agent.agent_node', '--ros-args', '-p', 'server_url:=http://127.0.0.1:18521',
                     '-p', f'token_file:={TOK}/secrets/agent-limo.token', '-p', 'robot_id:=limo', '-p', 'mode:=real', '-p', 'simulated:=false',
                     '-p', 'allow_missions:=false', '-p', 'onboard_mapping:=true', '-p', f'onboard_explore_params:={MD}/config/explore_light.yaml',
                     '-p', f'state_dir:={T}/agent_state_map'], MENV)
    wait(lambda: robot().get('online') and profile() != 'onboard_nav', 60, 0.5)
    startup_latch(tag)
    ok = wait(lambda: robot().get('online') and robot().get('reconciled') and safe_fresh() and profile() != 'onboard_nav' and worker() == 'IDLE', 120, 0.7)
    check(tag + '_mapping_agent_ready', ok, (profile(), worker(), onboard().get('safety'), mstate()))
    return ok


def stop_mapping_side():
    stop('magent'); stop('mstack'); clean('mapping')


def start_nav_side(tag):
    start('nstack', ['ros2', 'launch', str(ND / 'launch/light_navigation.launch.py'), 'start_sensors:=false', 'camera:=true'])
    start_nav_agent()
    wait(lambda: robot().get('online') and profile() == 'onboard_nav', 60, 0.5)
    startup_latch(tag)
    ok = wait(lambda: robot().get('online') and robot().get('reconciled') and profile() == 'onboard_nav' and safe_fresh(), 90, 0.7)
    check(tag + '_nav_agent_ready', ok, (profile(), onboard().get('safety')))
    return ok


def start_nav_agent():
    start('nagent', ['python3', '-u', '-m', 'limo_robot_agent.agent_node', '--ros-args', '-p', 'server_url:=http://127.0.0.1:18521',
                     '-p', f'token_file:={TOK}/secrets/agent-limo.token', '-p', 'robot_id:=limo', '-p', 'mode:=real', '-p', 'simulated:=false',
                     '-p', 'allow_missions:=false', '-p', 'onboard_navigation:=true', '-p', f'state_dir:={T}/agent_state_nav'], AENV)


def tool(name, *args):
    p = subprocess.run(PY + [str(APP / 'tools' / name), str(TOK / 'data'), *args], capture_output=True, text=True, timeout=60)
    return p.returncode, (p.stdout + p.stderr).strip()[-300:]


def localize(map_id, s0, tag):
    st, d = nav_call({'action': 'LOAD', 'map_version_id': map_id})
    got = keep_until(lambda: loc().get('status') == 'WAIT_INITIAL_POSE' and loc().get('map_version_id') == map_id, 70)
    check(tag + '_saved_map_loaded', got, (st, code(d), loc().get('status'), loc().get('detail')))
    p = in_map(truth3(), s0); nav_call({'action': 'INITIAL_POSE', 'x': p[0], 'y': p[1], 'yaw': p[2]})
    ok = keep_until(lambda: loc().get('status') == 'CONFIRMED', 100)
    if not ok:
        info[tag + '_diag'] = diag()
    check(tag + '_localized_on_saved_map', ok, (loc().get('status'), loc().get('match_ratio'), loc().get('detail'), [round(v, 2) for v in p]))
    return ok


def mission_on_path(key, s0, path, far=0.45):
    """저장 지도에서 '둘레 0.35 m 가 모두 FREE'인 칸 가운데 지금 위치에서 far~1.5 m 인 점을 가까운 순으로 목표로 낸다. 서버의 목표
    검사가 최종 판정이며 goal_invalid 면 다음 점을 쓴다(임무 생성 없음). 다른 거부 사유는 그대로 돌려준다.
    학습 메모: 짧게 만든 SLAM 지도는 로봇이 지나온 자리도 UNKNOWN 일 수 있어, 경로 점을 목표로 가정하면 안 된다."""
    import numpy as np, re
    d = sorted((OUT / 'saved_map_store/bundles').iterdir())[0]
    raw = (d / 'map.pgm').read_bytes(); head = raw.split(None, 4); w, h = int(head[1]), int(head[2])
    img = np.frombuffer(raw[-w * h:], np.uint8).reshape(h, w)
    y = (d / 'map.yaml').read_text(); res = float(re.search(r'resolution:\s*([\d.]+)', y)[1])
    ox, oy = [float(v) for v in re.search(r'origin:\s*\[(.*?)\]', y)[1].split(',')][:2]
    n = int(0.35 / res)
    pts = []
    now = in_map(truth3(), s0)
    for row in range(n, h - n, 3):
        for col in range(n, w - n, 3):
            if (img[row - n:row + n + 1, col - n:col + n + 1] == 254).all():
                q = (ox + (col + 0.5) * res, oy + (h - 1 - row + 0.5) * res, now[2])
                if far <= math.dist(q[:2], now[:2]) <= 1.5:
                    pts.append(q)
    pts.sort(key=lambda q: math.dist(q[:2], now[:2]))
    rejected, last = 0, (0, {}, None)
    for i, q in enumerate(pts[:40]):
        st, d = mission(round(q[0], 2), round(q[1], 2), f'{key}-{i}')
        last = (st, d, q)
        if not (st == 409 and code(d)[0] == 'goal_invalid'):
            break
        rejected += 1
    info[key] = {'candidates': len(pts), 'rejected_goal_invalid': rejected, 'goal': None if last[2] is None else [round(v, 2) for v in last[2]]}
    return last


def diag():
    """위치 확정 실패 때의 ROS 그래프 상태: 누가 TF·odom·scan·amcl_pose 를 내는지, odom→base TF 와 scan 의 시각 차이."""
    from tf2_msgs.msg import TFMessage
    from sensor_msgs.msg import LaserScan
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.qos import qos_profile_sensor_data
    got = {'tf': [], 'scan': [], 'amcl_pose': 0}
    now = lambda: node.get_clock().now().nanoseconds / 1e9
    subs = [node.create_subscription(TFMessage, '/tf', lambda m: got['tf'].extend((t.header.frame_id, t.child_frame_id, round(now() - t.header.stamp.sec - t.header.stamp.nanosec / 1e9, 3)) for t in m.transforms), 100),
            node.create_subscription(LaserScan, '/scan', lambda m: got['scan'].append(round(now() - m.header.stamp.sec - m.header.stamp.nanosec / 1e9, 3)), qos_profile_sensor_data),
            node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', lambda m: got.__setitem__('amcl_pose', got['amcl_pose'] + 1), 10)]
    time.sleep(6)
    for x in subs: node.destroy_subscription(x)
    pubs = {t: sorted(i.node_name for i in node.get_publishers_info_by_topic(t)) for t in ('/tf', '/tf_static', '/odom', '/scan', '/amcl_pose', '/initialpose', '/map')}
    pairs = {}
    for f, c, age in got['tf']:
        pairs.setdefault(f + '>' + c, []).append(age)
    return {'publishers': pubs, 'nodes': sorted(n for n in node.get_node_names()),
            'tf': {k: (len(v), min(v), max(v)) for k, v in pairs.items()}, 'scan_age': (len(got['scan']), min(got['scan'] or [0]), max(got['scan'] or [0])), 'amcl_pose': got['amcl_pose']}


try:
    subprocess.run(PY + [str(APP / 'scripts/web_mapping_tokens.py'), 'issue', str(TOK), 'limo', '60'], check=True, capture_output=True)
    start('world', PY + [str(OUT / 'snapshot/mock_world.py'), str(OUT)])
    start('server', SERVER, SENV); time.sleep(2)
    server_pid = procs['server'].pid
    s0 = wait(lambda: poses()[0][1:], 20)
    # S1 맵핑
    start_mapping_side('S1')
    states = []
    for path, body in (('facilities', {'facility_id': 'lab', 'name': 'lab'}), ('buildings', {'building_id': 'b1', 'facility_id': 'lab', 'name': 'b1'}),
                       ('floors', {'floor_id': 'f1', 'building_id': 'b1', 'level_name': 'L1'})):
        states.append(api('POST', '/map-registry/' + path, 'operator', body)[0])
    check('S1_floor_registered', states == [201, 201, 201], states)
    w0 = time.time(); st, d = mapping('START')
    check('S1_mapping_started', st == 202 and wait(lambda: mstate() == 'MAPPING', 40, 0.3), (st, code(d), mstate(), msess().get('detail')))
    far = keep_until(lambda: travelled(w0) > 0.8, 90, 0.5)   # 전환 시험이 목적: 탐색을 길게 두지 않는다(s3 에서 장시간 탐색 중 stall 래치)
    check('S1_model_moved', travelled(w0) > 0.5, (far, travelled(w0)))
    mapping_path = [x for x in poses() if x[0] >= w0]
    mapping('PAUSE'); check('S1_paused', wait(lambda: mstate() == 'PAUSED', 20, 0.3), (mstate(), msess().get('detail'))); keep_lease()
    st, d = mapping('SAVE', floor_id='f1')
    done = keep_until(lambda: (msess().get('command') or {}).get('status') in ('COMPLETED', 'FAILED'), 90)
    mid = (msess().get('registered') or {}).get('map_version_id')
    check('S1_saved_and_auto_registered', st == 202 and (msess().get('command') or {}).get('status') == 'COMPLETED' and mid, (done, (msess().get('command') or {}).get('status'), mid, msess().get('detail')))
    import shutil
    shutil.copytree(TOK / 'data/map_store', OUT / 'saved_map_store')          # 시험 지도(합성 환경)를 결과에 보존
    (OUT / 'mapping_start_pose.json').write_text(json.dumps({'s0': s0, 'path': [x[1:] for x in mapping_path]}))
    st, d = api('GET', '/map-registry/maps?floor_id=f1', 'viewer')
    check('S1_map_listed_unverified', st == 200 and any(m.get('map_version_id') == mid and m.get('verification_status') == 'UNVERIFIED' for m in d.get('maps', [])), (st, len(d.get('maps', []))))
    st, d = nav_call({'action': 'LOAD', 'map_version_id': mid})
    check('S1_navigation_refused_for_mapping_profile', st >= 400, (st, code(d)))
    st, d = mapping('STOP'); check('S1_mapping_stopped', wait(lambda: mstate() == 'STOPPED', 30, 0.3), (st, code(d), mstate(), msess().get('detail')))
    # S2 서버를 켜 둔 채 NAV 로
    stop_mapping_side()
    move_robot_to_open_spot(s0)
    start_nav_side('S2')
    check('S2_same_server_process', procs['server'].pid == server_pid and procs['server'].poll() is None, server_pid)
    st, d = mapping('START'); check('S2_mapping_refused_for_nav_profile', st >= 400, (st, code(d)))
    # 미검증 지도의 로딩 자체는 기존 정책상 허용되고(표시·확인용), 임무가 거부된다.
    st, d = nav_call({'action': 'LOAD', 'map_version_id': mid})
    got = keep_until(lambda: loc().get('map_version_id') == mid, 70)
    st2, d2 = mission(0.0, 0.0, 'sw-unv')
    check('S2_unverified_map_loads_but_mission_refused', st == 202 and got and st2 == 409 and (robot().get('navigation') or {}).get('map_verified') is not True,
          (st, st2, code(d2), (robot().get('navigation') or {}).get('verification_status')))
    rc, out = tool('verify_map.py', 'verify', mid, '--by', 'tester', '--measure', 'w:6.0:6.0', '--measure', 'h:5.0:5.0', '--layout-matches')
    check('S2_test_registry_verified', rc == 0, (rc, out))
    localize(mid, s0, 'S2')
    start_p = truth3(); t0 = time.monotonic(); w0 = time.time()
    unlatch('S2')
    st, d, g1 = mission_on_path('sw-m1', s0, mapping_path); m1 = d.get('mission_id')
    check('S2_mission_accepted', st in (200, 201, 202) and m1, (st, code(d)))
    if not m1:
        raise RuntimeError('S2 임무가 만들어지지 않아 이후 단계를 진행하지 않는다')
    keep_until(lambda: mstatus(m1) in ('SUCCEEDED', 'COMPLETED', 'FAILED', 'CANCELED', 'ABORTED'), 130)
    end = in_map(truth3(), s0)
    check('S2_mission_arrived', mstatus(m1) in ('SUCCEEDED', 'COMPLETED') and g1 and math.dist(end[:2], g1[:2]) < 0.5, (mstatus(m1), [round(v, 2) for v in end], g1 and [round(v, 2) for v in g1], travelled(w0)))
    # S3 주행 중 서버 재시작 → 이전 임무가 다시 실행되지 않아야 한다
    time.sleep(3); unlatch('S3'); st, d, _ = mission_on_path('sw-m2', s0, mapping_path, far=0.5); m2 = d.get('mission_id')
    moved = keep_until(lambda: len(moving_since(time.monotonic() - 2)) > 5, 40, 0.3)
    check('S3_second_mission_moving', m2 and moved, (st, code(d), m2 and mstatus(m2)))
    t0 = time.monotonic(); stop('server'); ev = stop_evidence(t0, 20)
    check('S3_output_stops_without_server', ev['quiet_tail'], ev)
    info['S3_stop_after_server_exit_s'] = ev['last_nonzero_s']
    start('server', SERVER, SENV)
    wait(lambda: robot().get('online'), 60, 0.5)
    t0 = time.monotonic(); time.sleep(25)
    check('S3_restart_runs_nothing', robot().get('online') and not moving_since(t0), (robot().get('online'), len(moving_since(t0)), mstatus(m2), (robot().get('state') or {}).get('safety')))
    check('S3_old_mission_not_active', mstatus(m2) not in ('RUNNING', 'ACTIVE', 'DISPATCHED', 'QUEUED', 'PENDING'), mstatus(m2))
    info['S3_robot_after_restart'] = {k: robot().get(k) for k in ('reconciled', 'reconciliation_required', 'safety_state')}
    server_pid = procs['server'].pid
    # S4 서버를 켜 둔 채 다시 맵핑
    stop('nagent'); stop('nstack'); clean('nav')
    start_mapping_side('S4')
    check('S4_same_server_process', procs['server'].pid == server_pid and procs['server'].poll() is None, server_pid)
    t0 = time.monotonic(); time.sleep(10)
    check('S4_no_motion_before_start', not moving_since(t0), len(moving_since(t0)))
    st, d = mission(0.0, 0.0, 'sw-m3'); check('S4_mission_refused_for_mapping_profile', st >= 400, (st, code(d)))
    w0 = time.time(); st, d = mapping('START')
    check('S4_new_mapping_session', st == 202 and wait(lambda: mstate() == 'MAPPING', 40, 0.3), (st, code(d), mstate(), msess().get('detail')))
    mapping('STOP'); check('S4_stopped', wait(lambda: mstate() == 'STOPPED', 30, 0.3), (mstate(), msess().get('detail')))
    check('no_motor_topic_publisher', node.count_publishers('/cmd_vel') == 0, node.count_publishers('/cmd_vel'))
    rows = [r.split(',') for d in WORLD_DIR for r in (d / 'world.csv').read_text().splitlines()]
    info['collisions'] = sum(1 for r in rows if len(r) > 1 and r[1] in ('COLLISION', 'LOW_COLLISION'))
    check('no_collision_in_model', info['collisions'] == 0, info['collisions'])
except Exception as exc:
    import traceback; traceback.print_exc(); check('harness_exception', False, repr(exc))
finally:
    for n in ('nagent', 'magent', 'nstack', 'mstack', 'world', 'server'):
        stop(n)
    clean('final')
    n_fail = sum(1 for r in res if not r[1])
    print('INFO', json.dumps(info, default=str)); print('SUMMARY pass=%d fail=%d' % (len(res) - n_fail, n_fail), flush=True)
    (OUT / 'result.json').write_text(json.dumps({'checks': res, 'fail': n_fail, 'info': info, 'real_robot': False}, indent=1, ensure_ascii=False, default=str))
    os._exit(1 if n_fail else 0)
