#!/usr/bin/env python3
"""[2026-12-04] 격리 종단: 12-03 에 LIMO 로 배포한 NAV 묶음(nav_1202_2115)의 런치·안전 계층·Agent 를 그대로 쓰고,
서버만 안내 후보로 바꿔 방문자 QR 안내를 끝까지 확인한다. 2D 모의 환경(실차·Gazebo 아님), 모터 출력은 /cmd_vel_locked(모형 바퀴)만.
도우미는 D28 web/tests/e2e_nav5.py 의 앞부분을 읽어 쓴다(원본 불변). 토큰 값은 출력하지 않는다."""
import json, math, os, signal, subprocess, sys, threading, time, urllib.error, urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent; CAND = HERE.parent; ROOT = CAND.parents[2]
D28SRC = ROOT / 'experiments/d28_light_onboard_20261202_L1a0'
DIST = D28SRC / 'deploy/dist/nav_1202_2115'                    # 배포 묶음의 노트북 사본(LIMO 디스크와의 대조는 별도)
APP = CAND / 'app/fleet_control'
helpers = (D28SRC / 'web/tests/e2e_nav5.py').read_text().split('\ntry:\n    subprocess.run')[0]
__file__ = str(DIST / 'web/tests/_virtual.py')
exec(compile(helpers, 'nav5_helpers', 'exec'))
SENV = {'PYTHONPATH': f'{APP}/server:{PP}'}                    # 서버만 후보
PY = ['python3', '-s', '-u']
GW = 'http://127.0.0.1:18523'
from std_msgs.msg import Bool
estop = node.create_publisher(Bool, '/safety/estop', 10)


def visitor(method, path, token, session, body=None):
    req = urllib.request.Request(GW + '/api/v1/visitor' + path, method=method, data=None if body is None else json.dumps(body).encode(),
                                 headers={'Authorization': 'Visitor ' + token, 'X-Visitor-Session': session, 'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req, timeout=6) as r: return r.status, json.loads(r.read() or b'{}')
    except urllib.error.HTTPError as e: return e.code, json.loads(e.read() or b'{}')
    except Exception as e: return 0, {'error': {'code': type(e).__name__}}


def rstate(token, session, rid):
    d = visitor('GET', '/requests/' + rid, token, session)[1]
    return d.get('status'), d.get('reason')


def register():
    from fleet_server.map_registry import MapRegistry
    reg = MapRegistry(str(TOK / 'data/map_registry.db'), str(TOK / 'data/map_store'))
    reg.create_facility('lab', 'lab'); reg.create_building('b1', 'lab', 'b1'); reg.create_floor('f1', 'b1', 'R107')
    out = {}
    for kind in ('A', 'B'):
        y, p = make_map(kind)
        r = reg.register_map_bundle(floor_id='f1', label='saved-' + kind, yaml_bytes=y, pgm_bytes=p, source_mode='SLAM_SAVED_BUNDLE', actor='t', actor_role='agent')
        out[kind] = (r.get('map_version') or r)['map_version_id']
    reg.close()
    return out


def tool(name, *args):
    p = subprocess.run(PY + [str(APP / 'tools' / name), str(TOK / 'data'), *args], capture_output=True, text=True, timeout=60)
    return p.returncode, (p.stdout + p.stderr).strip()[-300:]


def localize(map_id):
    nav_call({'action': 'LOAD', 'map_version_id': map_id})
    wait(lambda: loc().get('status') == 'WAIT_INITIAL_POSE' and loc().get('map_version_id') == map_id, 60, 0.5)
    tx, ty, tth = truth3(); nav_call({'action': 'INITIAL_POSE', 'x': tx, 'y': ty, 'yaw': tth})
    return wait(lambda: loc().get('status') == 'CONFIRMED', 90, 0.5)


def ready():
    return robot().get('online') and robot().get('reconciled') and (robot().get('agent') or {}).get('navigation_profile') == 'onboard_nav' and safe_fresh()


class Keep(threading.Thread):
    """운영자 화면이 하듯 제어권(Lease)을 계속 갱신한다."""
    def __init__(self): super().__init__(daemon=True); self.on = True
    def run(self):
        while self.on:
            try: api('POST', '/robots/limo/lock', body={'action': 'renew', 'ttl_s': 120})
            except Exception: pass
            time.sleep(5)


keeper = Keep()
try:
    subprocess.run(PY + [str(APP / 'scripts/web_mapping_tokens.py'), 'issue', str(TOK), 'limo', '60', '--with-admin'], check=True, capture_output=True)
    sys.path.insert(0, str(APP / 'server'))
    ids = register(); check('maps_registered', all(ids.values()), ids)
    rc, out = tool('verify_map.py', 'verify', ids['A'], '--by', 'tester', '--measure', 'w:6.0:6.4', '--measure', 'h:5.0:5.0', '--layout-matches')
    check('verify_refused_on_large_error', rc != 0 and '초과' in out, (rc, out))
    rc, out = tool('verify_map.py', 'verify', ids['A'], '--by', 'tester', '--measure', 'w:6.0:6.05', '--measure', 'h:5.0:4.96', '--layout-matches')
    check('verify_with_measurements', rc == 0 and 'VERIFIED' in out, (rc, out))
    rc, out = tool('verify_map.py', 'render', ids['A'], str(OUT / 'map_a.png')); check('verify_render_png', rc == 0, (rc, out))
    start('world', PY + [str(OUT / 'snapshot/mock_world.py'), str(OUT)])
    start('stack', ['ros2', 'launch', str(DIST / 'launch/light_navigation.launch.py'), 'start_sensors:=false', 'camera:=true'])
    start('server', PY + ['-m', 'fleet_server', 'serve', '--data-dir', str(TOK / 'data'), '--port', '18521', '--bind', '127.0.0.1', '--onboard-profile-switching', '--onboard-locked-mapping', '--onboard-navigation'], SENV)   # [d31] 통합 서버 구성
    time.sleep(2)
    start('gateway', PY + [str(APP / 'tools/visitor_gateway.py'), '--port', '18523', '--backend-port', '18521'], SENV)

    def start_agent():
        start('agent', ['python3', '-u', '-m', 'limo_robot_agent.agent_node', '--ros-args', '-p', 'server_url:=http://127.0.0.1:18521',
                        '-p', f'token_file:={TOK}/secrets/agent-limo.token', '-p', 'robot_id:=limo', '-p', 'mode:=real', '-p', 'simulated:=false',
                        '-p', 'allow_missions:=false', '-p', 'onboard_navigation:=true', '-p', f'state_dir:={T}/agent_state'], AENV)
    start_agent()
    check('deployed_agent_ready_on_candidate_server', wait(ready, 90, 0.5), (robot().get('agent') or {}).get('navigation_profile'))
    st, d = nav_call({'action': 'LOAD', 'map_version_id': ids['A']}); keeper.start()
    check('verified_map_localized', localize(ids['A']) and (robot().get('navigation') or {}).get('map_verified') is True, (loc().get('status'), (robot().get('navigation') or {}).get('verification_status')))
    st, d = api('POST', '/guide/destinations', 'operator', {'name': 'Mock desk', 'map_version_id': ids['A'], 'x': 3.0, 'y': 1.0, 'yaw': 0.0})
    check('destination_registered', st == 201, (st, code(d))); did = d.get('destination_id')
    st, d = api('POST', '/guide/destinations', 'operator', {'name': 'Far desk', 'map_version_id': ids['A'], 'x': 5.2, 'y': 4.2, 'yaw': 0.0})
    far = d.get('destination_id'); check('far_destination_registered', st == 201, (st, code(d)))
    st, d = api('POST', '/guide/service', 'operator', {'robot_id': 'limo', 'enabled': True, }); check('guide_service_open', st == 200 and d.get('effective') is True, (st, code(d), d.get('reason')))
    st, link = api('POST', '/visitor-links', 'operator', {'label': 'e2e'}); check('operator_cannot_issue_link', st == 403, (st, code(link)))
    st, link = api('POST', '/visitor-links', 'admin', {'label': 'e2e', 'ttl_s': 3600}); check('admin_issues_link', st == 201, (st, code(link)))
    tk = link['token']; S = lambda c: c * 24
    st, d = visitor('GET', '/destinations', tk, S('z'))
    check('unpublished_floor_hidden', st == 200 and not d.get('destinations'), (st, d.get('destinations')))
    st, d = visitor('POST', '/requests', tk, S('z'), {'destination_id': did}); check('unpublished_request_refused', st == 404, (st, code(d)))
    r1 = tool('visitor_publication.py', 'building', 'b1', 'allow', '--by', 'tester'); r2 = tool('visitor_publication.py', 'floor', 'f1', 'allow', '--by', 'tester')
    check('floor_published', r1[0] == 0 and r2[0] == 0, (r1, r2))
    av = wait(lambda: [x for x in visitor('GET', '/destinations', tk, S('z'))[1].get('destinations', []) if x.get('available')], 10, 0.5)
    check('destinations_available', av and len(av) == 2, av)
    # G1 방문자 요청 → 도착
    t0 = time.monotonic(); st, d = visitor('POST', '/requests', tk, S('a'), {'destination_id': did}); rid = d.get('request_id')
    check('G1_request_accepted', st == 201 and d.get('status') == 'ACCEPTED', (st, d.get('status'), d.get('reason')))
    seen = []
    wait(lambda: (seen.append(rstate(tk, S('a'), rid)[0]) or seen[-1]) in ('COMPLETED', 'FAILED', 'CANCELED'), 120, 0.7)
    tx, ty = truth(); err = round(math.hypot(tx - 3.0, ty - 1.0), 2)
    check('G1_completed_and_arrived', seen[-1] == 'COMPLETED' and err < 0.5, (sorted(set(seen)), err, round(time.monotonic() - t0, 1)))
    # G2 주행 중 방문자 취소 → 출력 정지
    time.sleep(3); st, d = visitor('POST', '/requests', tk, S('b'), {'destination_id': far}); rid = d.get('request_id')
    check('G2_request_accepted', d.get('status') == 'ACCEPTED', (st, d.get('status'), d.get('reason')))
    moved = wait(lambda: len(moving_since(time.monotonic() - 2)) > 5, 40, 0.3); time.sleep(1)
    t0 = time.monotonic(); visitor('POST', f'/requests/{rid}/cancel', tk, S('b')); ev = stop_evidence(t0, 6)
    check('G2_cancel_stops_output', moved and ev['quiet_tail'] and ev['last_nonzero_s'] < 2.0, (bool(moved), ev))
    check('G2_status_canceled', wait(lambda: rstate(tk, S('b'), rid)[0] == 'CANCELED', 20, 0.5), rstate(tk, S('b'), rid))
    # G3 주행 중 안전 차단 + 대기 요청 → 정지, 해제 뒤에도 재실행 없음
    time.sleep(3); st, d = visitor('POST', '/requests', tk, S('c'), {'destination_id': far}); r3 = d.get('request_id')
    moved3 = wait(lambda: len(moving_since(time.monotonic() - 2)) > 5, 40, 0.3)
    st, d = visitor('POST', '/requests', tk, S('d'), {'destination_id': did}); r4 = d.get('request_id')
    check('G3_second_request_queued', d.get('status') == 'QUEUED', (d.get('status'), d.get('reason')))
    check('G3_moving_before_latch', moved3 and moving_since(time.monotonic() - 1.0), (bool(moved3), len(moving_since(time.monotonic() - 1.0)), rstate(tk, S('c'), r3)))
    t0 = time.monotonic(); estop.publish(Bool(data=True)); time.sleep(0.3); estop.publish(Bool(data=True))
    ev = stop_evidence(t0, 8)
    check('G3_latch_stops_output', ev['quiet_tail'] and ev['last_nonzero_s'] < 1.0, ev)
    check('G3_waiting_request_dropped', wait(lambda: rstate(tk, S('d'), r4) == ('FAILED', 'ROBOT_BLOCKED'), 20, 0.5), rstate(tk, S('d'), r4))
    check('G3_active_request_not_running', wait(lambda: rstate(tk, S('c'), r3)[0] in ('FAILED', 'CANCELING', 'CANCELED'), 30, 0.5), rstate(tk, S('c'), r3))
    st, d = visitor('POST', '/requests', tk, S('e'), {'destination_id': did})
    check('G3_new_request_refused_while_latched', d.get('status') == 'UNAVAILABLE' and d.get('reason') == 'ROBOT_NOT_READY', (st, d.get('status'), d.get('reason')))
    estop.publish(Bool(data=False)); time.sleep(11)
    f = reset_cli.call_async(Trigger.Request()); wait(f.done, 5, 0.05)
    t0 = time.monotonic(); time.sleep(20)
    info['G3_after_release'] = {'reset': f.done() and (f.result().success, f.result().message), 'r3': rstate(tk, S('c'), r3), 'r4': rstate(tk, S('d'), r4),
                                'safety': onboard().get('safety'), 'missions': [(m.get('status')) for m in api('GET', '/missions?robot_id=limo', 'viewer')[1].get('missions', [])][:8]}
    check('G3_no_auto_resume_after_release', not moving_since(t0), (len(moving_since(t0)), info['G3_after_release']))
    # G4 위치 상실(틀린 초기 위치)
    nav_call({'action': 'INITIAL_POSE', 'x': 4.5, 'y': 3.2, 'yaw': 2.5}); time.sleep(8)
    st, d = visitor('POST', '/requests', tk, S('f'), {'destination_id': did})
    check('G4_refused_when_not_localized', d.get('status') == 'UNAVAILABLE' and d.get('reason') in ('ROBOT_NOT_LOCALIZED', 'ROBOT_NOT_READY'), (st, d.get('status'), d.get('reason'), loc().get('status')))
    # G5 미검증 지도
    ok = localize(ids['B'])
    st, d = visitor('POST', '/requests', tk, S('g'), {'destination_id': did})
    check('G5_refused_on_other_unverified_map', d.get('status') == 'UNAVAILABLE' and d.get('reason') in ('ROBOT_ON_OTHER_MAP', 'ROBOT_NOT_LOCALIZED'), (bool(ok), d.get('status'), d.get('reason')))
    # G6 통신 장애(Agent 정지)
    stop('agent'); time.sleep(10)
    st, d = visitor('POST', '/requests', tk, S('h'), {'destination_id': did})
    check('G6_refused_when_agent_gone', d.get('status') == 'UNAVAILABLE' and d.get('reason') in ('ROBOT_OFFLINE', 'ROBOT_NOT_READY'), (st, d.get('status'), d.get('reason')))
    t0 = time.monotonic(); start_agent(); wait(ready, 60, 0.5); time.sleep(8)
    check('G6_reconnect_runs_nothing', not moving_since(t0), len(moving_since(t0)))
    check('no_motor_topic_publisher', node.count_publishers('/cmd_vel') == 0, node.count_publishers('/cmd_vel'))
    rows = [r.split(',') for r in (OUT / 'world.csv').read_text().splitlines()]
    info['collisions'] = sum(1 for r in rows if len(r) > 1 and r[1] in ('COLLISION', 'LOW_COLLISION'))
    check('no_collision_in_model', info['collisions'] == 0, info['collisions'])
except Exception as exc:
    import traceback; traceback.print_exc(); check('harness_exception', False, repr(exc))
finally:
    keeper.on = False
    for n in ('gateway', 'agent', 'stack', 'world', 'server'):
        stop(n)
    for p in Path('/proc').iterdir():
        if p.name.isdigit():
            try:
                c = (p / 'cmdline').read_bytes()
                if b'/map_server\x00' in c or b'/amcl\x00' in c: os.kill(int(p.name), signal.SIGTERM)
            except (OSError, ProcessLookupError): pass
    n_fail = sum(1 for r in res if not r[1])
    print('INFO', json.dumps(info, default=str)); print('SUMMARY pass=%d fail=%d' % (len(res) - n_fail, n_fail), flush=True)
    (OUT / 'result.json').write_text(json.dumps({'checks': res, 'fail': n_fail, 'info': info, 'real_robot': False}, indent=1, ensure_ascii=False, default=str))
    os._exit(1 if n_fail else 0)
