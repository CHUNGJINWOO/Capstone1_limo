#!/usr/bin/env python3
"""저장 지도 항법 N-A 단계(시뮬 전용, 모터 잠금, Domain 231): 기존 구현 재사용 확인.
레지스트리 지도 LOAD → 초기 위치 → AMCL CONFIRMED → map→odom 발행자 → 목표 검사 → (VERIFIED 전환: Python API, 시험 증거) →
dry-run 임무 → 계획 경로 → 취소 → 로봇·driver 입력 불변 → 모드 이탈 시 map_server·amcl 종료.
사용: s0_nav_dryrun.py <run(--nav-dry-run --registry-from)> <결과 폴더(신규)>"""
import json, math, os, sys, threading, time, uuid
from pathlib import Path
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path as NavPath
from std_msgs.msg import Float64MultiArray
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile, DurabilityPolicy
from s0_api import Fleet

HERE = Path(__file__).resolve().parent; RUN = Path(sys.argv[1]).resolve(); OUT = Path(sys.argv[2]).resolve(); OUT.mkdir(parents=True)
assert os.environ.get('ROS_DOMAIN_ID') == '231' and os.environ.get('ROS_LOCALHOST_ONLY') == '1'
sys.path.insert(0, str(HERE / 'server'))
from fleet_server.map_registry import MapRegistry
f = Fleet(RUN); R = []; log = open(OUT / 'steps.jsonl', 'w', buffering=1); LEASE = {}


def rec(kind, **kw):
    log.write(json.dumps({'t': time.time(), 'kind': kind, **kw}, ensure_ascii=False, default=str) + '\n')


def check(n, ok, d=None):
    R.append((n, bool(ok))); rec('check', check=n, ok=bool(ok), detail=d)
    print(('PASS ' if ok else 'FAIL ') + n + ('' if ok else f' :: {json.dumps(d, ensure_ascii=False, default=str)[:600]}'), flush=True)
    return bool(ok)


rclpy.init(); node = rclpy.create_node('s0_nav_probe'); S = {'truth': None, 'drv': [], 'plan': [], 'tf': set()}
node.create_subscription(Float64MultiArray, '/sim/ground_truth', lambda m: S.update(truth=tuple(m.data[:3])), 20)
node.create_subscription(Twist, '/limo_driver/cmd_vel', lambda m: S['drv'].append((time.time(), m.linear.x, m.angular.z)) if abs(m.linear.x) > 1e-3 or abs(m.angular.z) > 1e-3 else None, 50)
node.create_subscription(NavPath, '/plan', lambda m: S['plan'].append((time.time(), len(m.poses))), 10)


def on_tf(m):
    for t in m.transforms:
        if t.header.frame_id.lstrip('/') == 'map':
            S['tf'].add((round(time.time()), t.child_frame_id))


node.create_subscription(TFMessage, '/tf', on_tf, 200)
node.create_subscription(TFMessage, '/tf_static', on_tf, QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
alive = threading.Event(); alive.set()
threading.Thread(target=lambda: [rclpy.spin_once(node, timeout_sec=0.02) for _ in iter(alive.is_set, False)], daemon=True).start()


def keep():
    while alive.is_set():
        time.sleep(5)
        if LEASE.get('epoch') is not None:
            f.req('POST', f'/robots/{f.rid}/lock', {'action': 'renew', 'ttl_s': 60}, timeout=2)


threading.Thread(target=keep, daemon=True).start()
nodes = lambda: sorted(n for n in node.get_node_names() if any(k in n for k in ('map_server', 'amcl', 'slam_toolbox', 'frontier')))
pubs = lambda t: sorted(i.node_name for i in node.get_publishers_info_by_topic(t))
loc = lambda: (((f.robot() or {}).get('state') or {}).get('localization')) or {}
nav = lambda **b: f.req('POST', f'/robots/{f.rid}/navigation', {**b, 'epoch': LEASE['epoch']})


def mode(target, want=('ACTIVE', 'FAILED')):
    st, res = f.set_mode(target, LEASE['epoch']); rec('mode', target=target, status=st, res=res)
    m = f.wait(lambda: (lambda o: o if (o.get('transition') or {}).get('state') in want else None)((f.mode() or {}).get('operating_mode', {})), 60)
    return st, m


try:
    st, res = f.lease('acquire'); LEASE['epoch'] = ((res or {}).get('lease') or res).get('epoch')
    ag = (f.robot() or {}).get('agent') or {}
    check('Agent: dry-run·저장 지도 위치 추정 보고', ag.get('real_nav_dry_run') is True and ag.get('navigation_localization') is True, ag)
    st, m = mode('NAVIGATION'); check('NAVIGATION 모드 ACTIVE', m and m.get('mode') == 'NAVIGATION' and m['transition']['state'] == 'ACTIVE', (st, m))
    reg = MapRegistry(str(RUN / 'fleet/map_registry.db'), str(RUN / 'fleet/map_store'))
    rows = reg.q('SELECT map_version_id, verification_status FROM map_versions ORDER BY created_at DESC'); mvid = rows[0]['map_version_id']; rec('maps', rows=[dict(r) for r in rows])
    reg.verify_map_version(mvid, status='VERIFIED', evidence={'method': 'offline_sim_test_only', 'note': 'N-A dry-run test'}, actor='sim_test', actor_role='admin', reason='offline sim')
    check('시험 지도 VERIFIED(Python API — 웹 경로 없음)', reg.get_map_version(mvid)['verification_status'] == 'VERIFIED')
    reg.close()
    st, res = nav(action='LOAD', map_version_id=mvid); rec('load', status=st, res=res); check('LOAD 접수', st == 202, (st, res))
    ok = f.wait(lambda: loc().get('status') in ('WAIT_INITIAL_POSE', 'FAILED') and loc(), 60)
    check('지도 로드 → WAIT_INITIAL_POSE', ok and ok.get('status') == 'WAIT_INITIAL_POSE', loc())
    check('/map 발행자 = map_server 하나, SLAM 없음', pubs('/map') == ['map_server'] and 'slam_toolbox' not in nodes(), (pubs('/map'), nodes()))
    x, y, th = S['truth']
    st, res = nav(action='INITIAL_POSE', x=x, y=y, yaw=th); check('초기 위치 접수', st == 202, (st, res))
    ok = f.wait(lambda: loc().get('status') in ('CONFIRMED', 'FAILED') and loc(), 90)
    check('위치 추정 CONFIRMED', ok and ok.get('status') == 'CONFIRMED', loc()); rec('localization', loc=loc())
    S['tf'].clear(); time.sleep(5)
    children = sorted({c for _, c in S['tf']})
    check('map 의 자식 TF 는 odom 하나, 발행 노드 amcl(SLAM 없음)', children == ['odom'] and 'amcl' in pubs('/tf') and 'slam_toolbox' not in pubs('/tf'), (children, pubs('/tf')))
    # 목표 검사: 로봇 주변에서 허용되는 점과 거부되는 점
    cands = [(x + d * math.cos(th + a), y + d * math.sin(th + a)) for d in (0.8, 0.6, 1.0, 0.5, 1.2) for a in (0, 0.5, -0.5, 1.0, -1.0, math.pi)]
    good = None
    for gx, gy in cands:
        res = f.get(f'/robots/{f.rid}/goal-check?x={gx:.3f}&y={gy:.3f}')
        if res.get('ok'):
            good = (gx, gy); break
    check('목표 검사: 허용 점 존재(localized)', good and res.get('localized') is True, res)
    bad = f.get(f'/robots/{f.rid}/goal-check?x=100&y=100'); check('목표 검사: 지도 밖 거부', bad.get('ok') is False, bad)
    st, res = f.req('POST', '/missions', {'robot_id': f.rid, 'goal': {'frame_id': 'map', 'x': good[0], 'y': good[1], 'yaw_rad': 0.0}, 'idempotency_key': uuid.uuid4().hex, 'lease_epoch': LEASE['epoch']})
    check('실제 임무 API 는 dry-run Agent 에서 거부', st == 409, (st, res))
    st, res = f.req('POST', f'/robots/{f.rid}/mapping', {'action': 'START', 'epoch': LEASE['epoch'], 'idempotency_key': uuid.uuid4().hex})
    check('NAVIGATION 중 맵핑 START 거부', st == 409, (st, res))
    d0 = S['truth']; t0 = time.time(); S['plan'].clear(); S['drv'].clear()
    st, res = f.req('POST', '/dry-run-missions', {'robot_id': f.rid, 'goal': {'frame_id': 'map', 'x': good[0], 'y': good[1], 'yaw_rad': 0.0}, 'idempotency_key': uuid.uuid4().hex, 'lease_epoch': LEASE['epoch']})
    rec('mission', status=st, res=res); mid = (res or {}).get('mission_id')
    if check('dry-run 임무 접수', st == 201 and mid, (st, res, (f.robot() or {}).get('safety_context'))):
        view = lambda: f.get(f'/missions/{mid}')
        m = f.wait(lambda: (lambda v: v if v.get('status') in ('EXECUTING', 'SUCCEEDED', 'FAILED', 'REJECTED', 'EXPIRED', 'CANCELED') else None)(view()), 30)
        check('임무 EXECUTING(Nav2 목표 수락)', m and m.get('status') == 'EXECUTING', view())
        time.sleep(6)
        check('전역 경로(/plan) 생성', any(t >= t0 and n > 1 for t, n in S['plan']), S['plan'][-3:])
        rec('localization_during', loc=loc())
        st, res = f.req('POST', f'/missions/{mid}/cancel', {}); check('취소 접수', st == 202, (st, res))
        m = f.wait(lambda: (lambda v: v if v.get('status') in ('CANCELED', 'SUCCEEDED', 'FAILED') else None)(view()), 30)
        check('취소 → CANCELED', m and m.get('status') == 'CANCELED', view())
        ex = lambda: (((f.robot() or {}).get('state') or {}).get('execution') or {})
        check('취소 뒤 활성 Nav2 목표 0', f.wait(lambda: (ex().get('nav2_goals') or {}).get('active_count') == 0 and ex().get('active') is None, 20), ex())
    moved = math.hypot(S['truth'][0] - d0[0], S['truth'][1] - d0[1])
    check('모터 잠금: 로봇 이동 0·driver 입력 구동 명령 0', moved < 0.005 and not S['drv'], (moved, S['drv'][:3]))
    st, m = mode('IDLE'); check('IDLE 전환', m and m.get('mode') == 'IDLE', (st, m))
    check('모드 이탈 → map_server·amcl 종료, /map 발행자 0', f.wait(lambda: not nodes() and not pubs('/map'), 30), (nodes(), pubs('/map')))
except Exception as exc:  # noqa: BLE001
    check('시나리오 실행 오류 없음', False, f'{type(exc).__name__}: {exc}')
finally:
    fails = sum(not ok for _, ok in R); (OUT / 'summary.json').write_text(json.dumps({'checks': R, 'fail': fails}, ensure_ascii=False, indent=1))
    print(f'nav_dryrun: {len(R)} 항목, 실패 {fails}', flush=True); alive.clear(); time.sleep(0.2); node.destroy_node(); rclpy.shutdown()
