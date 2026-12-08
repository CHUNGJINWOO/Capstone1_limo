#!/usr/bin/env python3
"""[Claude-06 12-03] 격리 종단: 실제 light_navigation 런치(Nav2·EKF·Claude-03 loc_v2 입력 관문·light_safety) + 후보 서버·Agent(실제 map_server·AMCL)
+ 2D 모의 환경(실차·Gazebo 아님). 모터 출력은 /cmd_vel_locked(모형 바퀴)만. 사용: e2e_select.py <결과 폴더> <A|SYM|COR|F>
  A: 정상 자동 추정 · 잘못된/낡은 /initialpose · 다른 지도 · UART 단절/복구 · 눈 확인 · 새 임무
  SYM: 닮은 두 곳(후보 선택, 오선택)   COR: 복도   F: Claude-03 Agent로 거짓(쌍둥이) 위치를 확정시켜 눈 확인 없이 풀리지 않는지"""
import json, math, os, signal, subprocess, sys, threading, time
from pathlib import Path

HERE = Path(__file__).resolve().parent; SEL = HERE.parent; ROOT = SEL.parents[2]
BUNDLE = SEL / 'bundle'
SCEN = sys.argv[2]
os.environ['WORLD'] = {'A': 'A', 'SYM': 'SYM', 'COR': 'COR', 'F': 'SYM', 'G': 'A', 'U': 'A'}[SCEN]
ref = ROOT / 'experiments/d28_light_onboard_20261202_L1a0/web/tests/e2e_nav5.py'
helpers = ref.read_text().split('\ntry:\n    subprocess.run')[0]
sys.argv = [sys.argv[0], sys.argv[1]]
# 도우미(서버·Agent API, 프로세스 관리, /cmd_vel_locked 기록)는 Claude-04의 NAV 종단 시험 것을 그대로 쓴다. 경로만 내 후보 묶음으로.
__file__ = str(BUNDLE / 'web/tests/_virtual.py')
exec(compile(helpers, 'nav5_helpers', 'exec'))
sys.path.insert(0, str(HERE))
import worlds
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import String

if SCEN == 'F':
    U = ROOT / 'experiments/d28_light_onboard_20261202_L1a0/uart_recovery_1203'
    AENV = {'PYTHONPATH': f"{U}/loc_v2/agent_pkg:{PP}"}                    # Claude-03 Agent(읽기만)
    SENV = {'PYTHONPATH': f"{U}/dist/uart_nav_c4/web/bundle5/server:{PP}"}   # 그 Agent의 짝인 서버
gate = {}
node.create_subscription(String, '/localization/status', lambda m: gate.update(json.loads(m.data)), 10)
ip_pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
SERVER_CMD = []
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
scan_rx = []
node.create_subscription(LaserScan, '/scan', lambda m: scan_rx.append((time.time(), time.time() - m.header.stamp.sec - m.header.stamp.nanosec * 1e-9)) if len(scan_rx) < 1200 else None, qos_profile_sensor_data)


def initialpose(x, y, yaw, age=0.0):
    m = PoseWithCovarianceStamped(); m.header.frame_id = 'map'
    t = node.get_clock().now().nanoseconds - int(age * 1e9)
    m.header.stamp.sec, m.header.stamp.nanosec = divmod(t, 1_000_000_000)
    m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    m.pose.covariance[0] = m.pose.covariance[7] = m.pose.covariance[35] = 0.06
    wait(lambda: ip_pub.get_subscription_count() >= 1, 5)
    ip_pub.publish(m)


def reset():
    f = reset_cli.call_async(Trigger.Request()); wait(f.done, 5, 0.05)
    r = f.result() if f.done() else None
    return None if r is None else (r.success, r.message)


def safety(): return onboard().get('safety') or {}
def st_(): return loc().get('status')
def nav(): return robot().get('navigation') or {}
def search(): return loc().get('autoloc') or {}
def pose_err(p, t=None):
    a = loc().get('amcl_pose') or {}; t = t or truth3()
    if not a: return None
    return (round(math.hypot(a['x'] - t[0], a['y'] - t[1]), 2), round(abs(math.degrees(math.atan2(math.sin(a['yaw'] - t[2]), math.cos(a['yaw'] - t[2])))), 1))


def good(e): return e is not None and e[0] < 0.4 and e[1] < 15
def brief():
    l = loc(); s = search()
    return dict(status=l.get('status'), detail=(l.get('detail') or '')[:90], ratio=l.get('match_ratio'), source=l.get('pose_source'), refused=l.get('pose_refused'),
                note=l.get('verify_note'), search=(s.get('status'), len(s.get('candidates') or [])), inputs=(l.get('inputs') or {}).get('localization'),
                need=l.get('recovery_need'), gate=(gate.get('localization'), gate.get('localization_need')), err=pose_err(None))


def never(fn, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if fn(): return False
        keep_lease(); time.sleep(0.5)
    return True


def until(fn, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        try:
            v = fn()
        except Exception:
            v = None
        if v: return v
        keep_lease(); time.sleep(0.5)
    return None


def refused_mission(key, goal):
    s, d = mission(goal[0], goal[1], key)
    return s == 409, (s, code(d))


def quiet(t0):
    return not any(authority_between(t0, time.monotonic())) and not moving_since(t0)


def load(mid):
    s, d = nav_call({'action': 'LOAD', 'map_version_id': mid})
    rid = (d.get('request') or {}).get('request_id')
    ok = rid is not None and until(lambda: loc().get('request_id') == rid and st_() not in ('LOADING', 'IDLE'), 60)
    if not ok:
        check('load_request_applied', False, (s, code(d), brief()))
    return s


def pick(near_pose):
    """현재 후보 목록에서 near_pose(x,y,yaw)에 가장 가까운 것을 서버에 선택 요청."""
    s = search()
    c = min(s.get('candidates') or [], key=lambda c: math.hypot(c['x'] - near_pose[0], c['y'] - near_pose[1]), default=None)
    if c is None: return None, None, None
    st, d = nav_call({'action': 'INITIAL_POSE_CANDIDATE', 'search_id': s['search_id'], 'candidate_id': c['id']})
    return c, st, (code(d), s['search_id'])


def drop(on):
    p = OUT / 'drop_odom'
    if on: p.write_text('')
    else: p.unlink(missing_ok=True)


def outage(label, move_to=None):
    t0 = time.monotonic(); drop(True)
    ok = until(lambda: gate.get('localization') == 'INVALID' and st_() != 'CONFIRMED', 10)
    check(label + '_input_loss_invalidates', ok, brief())
    if move_to:
        (OUT / 'teleport').write_text('%f %f %f' % move_to)
    return t0


def recover(label):
    drop(False)
    check(label + '_inputs_back_but_still_invalid', until(lambda: (loc().get('inputs') or {}).get('ok') is True and gate.get('localization') == 'INVALID', 15), brief())


def eye_check_body():
    l = loc(); i = l.get('inputs') or {}
    rc = nav().get('recovery') or {}; q = rc.get('request') or {}          # [12-04] 화면이 보내는 것과 같은 값(복구 세션·지도 버전)
    return {'action': 'POSE_CHECK', 'session_id': rc.get('session_id'), 'map_version_id': q.get('map_version_id') or (nav().get('request') or {}).get('map_version_id'),
            'seq': q.get('seq', l.get('initial_pose_seq')), 'boot': q.get('boot', i.get('boot')), 'loc_epoch': q.get('loc_epoch', i.get('loc_epoch')), 'stamp': q.get('stamp', i.get('pose_stamp'))}


def eye_wait():
    return st_() == 'CONVERGING' and loc().get('recovery_need') == 'UNPROVEN_EYE_CHECK'


def waiting_eye():
    return st_() == 'UNCONFIRMED_AFTER_INPUT_LOSS' and loc().get('recovery_need') == 'OPERATOR_CHECK'


def drive_to(goal, key, label):
    tm = time.monotonic(); s, d = mission(goal[0], goal[1], key); mid = d.get('mission_id')
    check(label + '_new_mission_accepted', s in (200, 201) and mid, (s, code(d), brief()))
    if not mid: return
    until(lambda: mstatus(mid) in ('SUCCEEDED', 'FAILED', 'CANCELED', 'REJECTED', 'EXPIRED'), 120)
    tx, ty = truth(); e = round(math.hypot(tx - goal[0], ty - goal[1]), 2)
    check(label + '_arrived_in_model', mstatus(mid) == 'SUCCEEDED' and e < 0.5, (mstatus(mid), e))


# ============================================================ 시나리오
def scen_A():
    T0 = (1.0, 1.0, 0.3)
    # 1 정상 자동 추정 (사람 입력 없음)
    t0 = time.monotonic(); load(ids['A'])
    ok = until(lambda: st_() == 'CONFIRMED', 120)
    p = brief()
    check('S1_auto_confirmed_without_input', ok and loc().get('pose_source') == 'auto' and good(pose_err(None)), (brief(), p))
    check('S1_no_motion_no_authority_without_mission', quiet(t0), len(moving_since(t0)))
    drive_to((3.0, 1.0), 'a1', 'S1')
    time.sleep(3); keep_lease()
    # 5 잘못된 외부 /initialpose (확정 상태에서)
    until(lambda: st_() == 'CONFIRMED', 30)
    t0 = time.monotonic(); initialpose(4.5, 3.8, 2.5)
    check('S5_foreign_wrong_pose_drops_confirmation', until(lambda: st_() != 'CONFIRMED', 5), brief())
    r = refused_mission('s5', (2.0, 1.0)); check('S5_mission_refused', r[0], (r, brief()))
    bad = []
    def watch():
        if st_() == 'CONFIRMED':
            e = pose_err(None)
            if not good(e): bad.append(e)
            return True
    check('S5_recovers_by_new_search_and_never_confirms_wrong', until(watch, 120) and not bad, (bad, brief()))
    check('S5_no_motion', quiet(t0), len(moving_since(t0)))
    # 6 낡은 /initialpose · 오래된 후보 요청
    old_search = (search().get('search_id'))
    t0 = time.monotonic(); initialpose(4.5, 3.8, 2.5, age=120.0)
    check('S6_old_stamp_foreign_pose_also_drops', until(lambda: st_() != 'CONFIRMED', 5), brief())
    s, d = nav_call({'action': 'INITIAL_POSE_CANDIDATE', 'search_id': 'old-1', 'candidate_id': 1})
    check('S6_unknown_search_id_refused', s == 409, (s, code(d)))
    bad.clear(); check('S6_reconfirms_only_truth', until(watch, 120) and not bad, (bad, brief()))
    l = loc(); i = l.get('inputs') or {}
    body = {'action': 'POSE_CHECK', 'session_id': '0' * 20, 'map_version_id': l.get('map_version_id'), 'seq': l.get('initial_pose_seq'),
            'boot': i.get('boot'), 'loc_epoch': i.get('loc_epoch'), 'stamp': i.get('pose_stamp')}
    pre = (st_(), l.get('recovery_need'), body['map_version_id'] == ids['A'], nav().get('recovery', {}).get('session_id'))
    s, d = nav_call(body)
    check('S6_eye_check_refused_when_not_waiting', pre[0] == 'CONFIRMED' and pre[2] and pre[3] is None and s == 409 and code(d)[0] == 'nothing_to_check', (pre, s, code(d)))
    check('S6_no_motion', quiet(t0), len(moving_since(t0)))
    # 7 다른 지도
    t0 = time.monotonic(); load(ids['B']); until(lambda: st_() == 'WAIT_INITIAL_POSE' and loc().get('map_version_id') == ids['B'], 60)
    stayed = never(lambda: st_() == 'CONFIRMED', 45)
    first = brief()
    check('S7_wrong_map_not_confirmed', stayed, first)
    tried = []                                                  # 다른 지도에서 후보가 나오는지는 실행마다 다르다 → 항목은 하나로 고정
    for c in list(search().get('candidates') or []) if search().get('status') == 'SELECT' else []:
        cc, s, d = pick((c['x'], c['y'], c['yaw']))
        tried.append((c['id'], never(lambda: st_() == 'CONFIRMED', 25), s, brief()))
        until(lambda: st_() == 'WAIT_INITIAL_POSE' and search().get('status'), 80)
    info['S7_wrong_map_candidates_tried'] = len(tried)
    print('INFO S7 wrong-map candidates exercised:', len(tried), '' if tried else '(NOT_EXERCISED this run)', flush=True)
    check('S7_wrong_map_no_candidate_confirmed', all(t[1] for t in tried), ('exercised=%d' % len(tried), tried))
    s, d = nav_call({'action': 'INITIAL_POSE_CANDIDATE', 'search_id': old_search or 'x', 'candidate_id': 1})
    check('S7_candidate_from_previous_map_session_refused', s == 409, (s, code(d)))
    s, d = nav_call({'action': 'INITIAL_POSE', 'x': 1.0, 'y': 1.0, 'yaw': 0.3})
    check('S7_true_coordinates_on_wrong_map_not_confirmed', never(lambda: st_() == 'CONFIRMED', 40), (s, brief()))
    r = refused_mission('s7', (2.0, 1.0)); check('S7_mission_refused', r[0], r); check('S7_no_motion', quiet(t0), len(moving_since(t0)))
    # 8 UART 단절 중 위치 입력
    load(ids['A']); check('S8_pre_confirmed', until(lambda: st_() == 'CONFIRMED', 150), brief())
    s, d = mission(5.2, 4.2, 'a8'); old_mid = d.get('mission_id'); check('S8_mission_running', old_mid and until(lambda: len(moving_since(time.monotonic() - 2)) > 5, 40), (s, code(d)))
    t0 = outage('S8')
    ev = stop_evidence(t0, 6); keep_lease()
    check('S8_output_stops', ev['last_nonzero_s'] < 2.0 and ev['quiet_tail'], ev)
    s, d = nav_call({'action': 'INITIAL_POSE', 'x': truth3()[0], 'y': truth3()[1], 'yaw': truth3()[2]})
    check('S8_pose_during_outage_refused_by_server', s == 409 and code(d)[0] == 'inputs_not_healthy', (s, code(d)))
    initialpose(*truth3())                                     # 서버를 우회한 직접 발행
    time.sleep(3)
    check('S8_direct_initialpose_during_outage_keeps_invalid', gate.get('localization') == 'INVALID', brief())
    r = reset(); check('S8_safety_reset_refused', r is not None and r[0] is False, r)
    t1 = time.monotonic(); recover('S8')
    check('S8_waits_for_eye_check_after_auto_relocalization', until(waiting_eye, 150), brief())
    check('S8_relocalized_pose_is_truth', good(pose_err(None)), pose_err(None))
    # 5' 복구 대기 중 잘못된 자동 /initialpose 게시
    initialpose(4.5, 3.8, 2.5); time.sleep(4)
    check('S5b_foreign_pose_during_invalid_does_not_unlock', gate.get('localization') == 'INVALID' and st_() != 'CONFIRMED', brief())
    r = reset(); check('S5b_reset_refused', r is not None and r[0] is False, r)
    check('S5b_returns_to_eye_wait', until(waiting_eye, 150), brief())
    initialpose(*truth3()); time.sleep(4)
    check('S5c_foreign_even_correct_pose_does_not_unlock', gate.get('localization') == 'INVALID' and st_() != 'CONFIRMED', brief())
    check('S5c_returns_to_eye_wait', until(waiting_eye, 150), brief())
    stale = eye_check_body()
    # 9 복구 뒤 재검증 실패: 단절 중 로봇을 옮기고, 옮기기 전 위치를 입력
    before = truth3()
    outage('S9', move_to=(5.2, 1.9, 2.0)); time.sleep(2); recover('S9'); time.sleep(3)
    s, d = nav_call(stale); check('S9_eye_check_from_previous_session_refused', s == 409, (s, code(d)))
    until(lambda: st_() in ('WAIT_INITIAL_POSE', 'CONVERGING', 'UNCONFIRMED_AFTER_INPUT_LOSS'), 20)
    s, d = nav_call({'action': 'INITIAL_POSE', 'x': before[0], 'y': before[1], 'yaw': before[2]})
    sent_seq = ((d.get('request') or {}).get('initial_pose') or {}).get('seq')
    check('S9_old_location_request_accepted_as_request_only', s in (200, 202) and sent_seq is not None, (s, code(d), sent_seq))
    wrong_confirm = []
    def w9():
        if loc().get('initial_pose_seq') == sent_seq and st_() in ('CONFIRMED', 'UNCONFIRMED_AFTER_INPUT_LOSS') and not good(pose_err(None)):
            wrong_confirm.append(brief()); return True
    check('S9_old_location_after_move_fails_verification', never(w9, 50), (s, code(d), wrong_confirm[:1], brief()))
    check('S9_still_invalid_or_waiting', gate.get('localization') == 'INVALID', brief())
    # 10 정상 복구 → 눈 확인 → 해제 → 새 임무
    got = until(waiting_eye, 180)
    info['S10_before'] = brief()
    check('S10_relocalizes_after_move', got and good(pose_err(None)), brief())
    r = reset(); check('S10_reset_refused_before_eye_check', r is not None and r[0] is False, r)
    r = refused_mission('s10-early', (3.0, 1.0)); check('S10_mission_refused_before_eye_check', r[0], r)
    stages = {s['key']: s['state'] for s in (nav().get('recovery') or {}).get('stages') or []}; info['S10_stages_before_check'] = stages
    check('M_stages_separate_before_check', stages.get('sensor') == 'ok' and stages.get('human') == 'wait' and stages.get('permit') == 'wait', stages)
    body = eye_check_body(); body_bad = dict(body, stamp='1')
    check('M_positive_control_session_offered', bool(body.get('session_id') and body.get('map_version_id')), body)
    s, d = nav_call(dict(body, map_version_id=ids['A'] + 'x')); check('M_check_for_other_map_refused', s == 409 and code(d)[0] == 'map_version_mismatch', (s, code(d)))
    s, d = nav_call(dict(body, session_id='0' * 20)); check('M_check_for_other_session_refused', s == 409 and code(d)[0] == 'recovery_session_changed', (s, code(d)))
    s, d = api('POST', '/robots/limo/navigation', 'viewer', dict(body, epoch=lease())); check('M_viewer_check_refused', s == 403, (s, code(d)))
    s, d = api('POST', '/robots/limo/navigation', 'operator', dict(body, epoch=-1)); check('M_check_with_wrong_lease_epoch_refused', s == 409, (s, code(d)))
    s, d = nav_call(body_bad); check('S10_eye_check_with_wrong_stamp_refused', s == 409, (s, code(d)))
    s, d = nav_call(body); check('S10_eye_check_accepted', s in (200, 202), (s, code(d), body))
    check('M_check_alone_keeps_safety_latched', safety().get('latched') is True, safety())
    s, d = nav_call(body); check('M_immediate_duplicate_refused', s == 409 and code(d)[0] in ('duplicate_request', 'nothing_to_check'), (s, code(d)))
    check('S10_gate_valid_and_confirmed', until(lambda: gate.get('localization') == 'VALID' and st_() == 'CONFIRMED', 20), brief())
    t2 = time.monotonic()
    check('S10_still_no_motion_before_reset_and_new_mission', never(lambda: moving_since(t1), 6) and safety().get('latched') is True, (safety(), len(moving_since(t1))))
    s, d = nav_call(body); check('M_used_check_cannot_be_replayed', s == 409 and code(d)[0] in ('duplicate_request', 'nothing_to_check', 'recovery_session_changed'), (s, code(d)))
    check('S10_old_mission_not_resumed', old_mid and mstatus(old_mid) in ('CANCELED', 'FAILED', 'EXPIRED', 'REJECTED', 'UNKNOWN') and quiet(t1), (old_mid, old_mid and mstatus(old_mid)))
    r = reset(); check('S10_operator_reset_accepted', r is not None and r[0] is True, r)
    t3 = time.monotonic()
    check('S10_reset_alone_does_not_move', never(lambda: moving_since(t3), 8), len(moving_since(t3)))
    until(safe_fresh, 20); drive_to((3.0, 1.0), 'a10', 'S10')


def scen_SYM():
    me = (1.5, 1.2, 0.3); twin = (4.5, 2.8, 0.3 - math.pi)
    t0 = time.monotonic(); load(ids['A'])
    got = until(lambda: search().get('status') == 'SELECT', 90)
    c = search().get('candidates') or []
    both = any(math.hypot(k['x'] - me[0], k['y'] - me[1]) < 0.4 for k in c) and any(math.hypot(k['x'] - twin[0], k['y'] - twin[1]) < 0.4 for k in c)
    check('S3_two_candidates_offered_not_auto_applied', got and both and st_() == 'WAIT_INITIAL_POSE' and loc().get('initial_pose_seq') is None, (c, brief()))
    r = refused_mission('s3', (2.5, 1.2)); check('S3_mission_refused_before_choice', r[0], r)
    sid = search().get('search_id')
    s, d = nav_call({'action': 'INITIAL_POSE_CANDIDATE', 'search_id': sid, 'candidate_id': 99})
    check('S3_nonexistent_candidate_refused', s == 409, (s, code(d)))
    cc, s, d = pick(me); check('S3_selection_accepted_as_request_only', s in (200, 202) and st_() != 'CONFIRMED', (s, d, brief()))
    s2, d2 = nav_call({'action': 'INITIAL_POSE_CANDIDATE', 'search_id': sid, 'candidate_id': cc['id']})
    check('S6_duplicate_selection_refused', s2 == 409, (s2, code(d2)))
    check('S3_selection_among_look_alikes_waits_for_eye_check', until(eye_wait, 60) and good(pose_err(None)), brief())
    check('S3_not_confirmed_without_eye_check', never(lambda: st_() == 'CONFIRMED', 75) and eye_wait(), brief())
    r = refused_mission('s3b', (2.5, 1.2)); check('S3_mission_refused_while_waiting_eye', r[0], r)
    s, d = nav_call(dict(eye_check_body(), stamp='1')); check('S3_eye_check_wrong_stamp_refused', s == 409, (s, code(d)))
    s, d = nav_call(eye_check_body()); check('S3_eye_check_accepted', s in (200, 202), (s, code(d)))
    ok = until(lambda: st_() == 'CONFIRMED', 20)
    check('S3_selected_confirmed_after_reverification_and_eye_check', ok and loc().get('pose_source') == 'candidate' and loc().get('verified') is True and good(pose_err(None)), brief())
    check('S3_no_motion_without_mission', quiet(t0), len(moving_since(t0)))
    # 4a 맞지 않는 위치 입력
    t0 = time.monotonic(); load(ids['A']); until(lambda: search().get('status') == 'SELECT', 90)
    s, d = nav_call({'action': 'INITIAL_POSE', 'x': 3.0, 'y': 2.0, 'yaw': 1.5})
    check('S4a_contradicting_pose_not_confirmed', never(lambda: st_() == 'CONFIRMED', 45), (s, brief()))
    # 4b 닮은 쌍둥이 오선택(처음 로딩): 한계의 측정
    load(ids['A']); until(lambda: search().get('status') == 'SELECT', 90)
    cc, s, d = pick(twin)
    got = until(eye_wait, 60)
    check('S4b_wrong_twin_not_confirmed_without_eye_check', got and not good(pose_err(None)) and never(lambda: st_() == 'CONFIRMED', 30), brief())
    r = refused_mission('s4b', (2.5, 1.2)); check('S4b_mission_refused', r[0], r)
    s, d = nav_call(eye_check_body())                          # 한계의 측정: 사람이 틀린 표시를 '맞다'고 확인하면?
    wrong = until(lambda: st_() == 'CONFIRMED', 20)
    info['S4b_wrong_twin_with_wrong_eye_check'] = dict(confirmed=bool(wrong), **brief())
    print('INFO S4b wrong twin + wrong eye check → confirmed =', bool(wrong), brief(), flush=True)
    check('S4b_no_motion_without_mission', quiet(t0), len(moving_since(t0)))
    # 4c 단절 복구 뒤의 오선택: 눈 확인 전에는 풀리지 않는다
    t0 = outage('S4c'); time.sleep(2); recover('S4c')
    until(lambda: search().get('status') == 'SELECT', 90)
    cc, s, d = pick(twin)
    got = until(waiting_eye, 90)
    check('S4c_wrong_twin_after_recovery_stays_invalid_without_eye_check', got and gate.get('localization') == 'INVALID', brief())
    r = reset(); check('S4c_reset_refused', r is not None and r[0] is False, r)
    r = refused_mission('s4c', (2.5, 1.2)); check('S4c_mission_refused', r[0], r)
    check('S4c_no_motion', quiet(t0 + 3), len(moving_since(t0 + 3)))


def scen_COR():
    t0 = time.monotonic(); load(ids['A'])
    got = until(lambda: search().get('status') in ('CORRIDOR', 'NONE', 'TOO_MANY', 'SELECT', 'UNIQUE'), 90)
    check('S2_corridor_no_candidates_no_auto', got and search().get('status') not in ('UNIQUE', 'SELECT') and not search().get('candidates') and st_() == 'WAIT_INITIAL_POSE', brief())
    r = refused_mission('s2', (16.0, 0.9)); check('S2_mission_refused', r[0], r)
    s, d = nav_call({'action': 'INITIAL_POSE', 'x': 14.0, 'y': 0.9, 'yaw': 0.0})
    check('S2_typed_true_pose_in_featureless_corridor_not_confirmed', never(lambda: st_() == 'CONFIRMED', 50), (s, brief()))
    s, d = nav_call({'action': 'INITIAL_POSE', 'x': 9.0, 'y': 0.9, 'yaw': 0.0})
    check('S2_typed_wrong_pose_along_corridor_not_confirmed', never(lambda: st_() == 'CONFIRMED', 50), (s, brief()))
    check('S2_no_motion', quiet(t0), len(moving_since(t0)))


def gate_process():
    for p in Path('/proc').iterdir():                       # 전용 PID 이름공간 안에서만 보인다
        if p.name.isdigit():
            try:
                argv = (p / 'cmdline').read_bytes().split(b'\0')[:-1]
            except OSError:
                continue
            if any(a.endswith(b'ekf_input_gate_node.py') for a in argv) and argv[0].endswith(b'python3'):
                return int(p.name), [a.decode() for a in argv]
    return None, None


def scen_G():
    """[12-04] 입력 관문만 죽였다 다시 띄워도 위치 잠금이 사라지지 않는가(배포 금지 사유였던 우회)."""
    load(ids['A']); check('G0_confirmed', until(lambda: st_() == 'CONFIRMED', 120), brief())
    if safety().get('latched'): reset()
    check('G0_safety_normal', until(safe_fresh, 20), safety())
    old_boot = gate.get('localization_boot'); pid, argv = gate_process()
    check('G0_gate_process_found', pid is not None, argv)
    t0 = time.monotonic(); os.kill(pid, signal.SIGKILL)
    check('G1_gate_dead_latches_safety', until(lambda: safety().get('latched') is True, 10), safety())
    r = refused_mission('g1', (3.0, 1.0)); check('G1_mission_refused', r[0], r)
    time.sleep(3); start('gate2', argv)
    check('G2_restarted_gate_stays_invalid', until(lambda: gate.get('localization_boot') not in (None, old_boot), 20) and gate.get('localization') == 'INVALID', brief())
    check('G2_not_confirmed_after_restart', never(lambda: gate.get('localization') == 'VALID', 8) and st_() != 'CONFIRMED', brief())
    r = reset(); check('G2_reset_refused', r is not None and r[0] is False, r)
    initialpose(*truth3()); time.sleep(6)
    check('G3_direct_initialpose_does_not_unlock', gate.get('localization') == 'INVALID' and st_() != 'CONFIRMED', brief())
    r = reset(); check('G3_reset_refused', r is not None and r[0] is False, r)
    r = refused_mission('g3', (3.0, 1.0)); check('G3_mission_refused', r[0], r)
    got = until(waiting_eye, 180)
    check('G4_relocalizes_and_waits_for_person', got and good(pose_err(None)) and gate.get('localization') == 'INVALID', brief())
    check('G4_no_output_since_gate_death', quiet(t0 + 0.6), (len(moving_since(t0 + 0.6)),))
    body = eye_check_body()
    s, d = nav_call(dict(body, boot=old_boot)); check('G4_check_with_previous_gate_boot_refused', s == 409, (s, code(d)))
    s, d = nav_call(body); check('G5_check_accepted', s == 202, (s, code(d)))
    check('G5_gate_valid', until(lambda: gate.get('localization') == 'VALID' and st_() == 'CONFIRMED', 20), brief())
    t1 = time.monotonic()
    check('G5_still_latched_and_still', never(lambda: moving_since(t1), 6) and safety().get('latched') is True, safety())
    r = reset(); check('G5_operator_reset_accepted', r is not None and r[0] is True, r)
    t2 = time.monotonic(); check('G5_reset_alone_does_not_move', never(lambda: moving_since(t2), 6), len(moving_since(t2)))
    until(safe_fresh, 20); drive_to((3.0, 1.0), 'g5', 'G5')
    stop('gate2')


def server_restart():
    stop('server'); time.sleep(3)
    start('server', SERVER_CMD, SENV)


def base(text):
    (OUT / 'base_state').write_text(text)


def recovery(): return nav().get('recovery') or {}
def link(): return next((s for s in recovery().get('stages') or [] if s['key'] == 'link'), {})
def uart_ok(): return (onboard().get('uart') or {}).get('ok')
def why_latched(word): return safety().get('latched') is True and word in str(safety().get('reason'))


def scen_U():
    """[12-04] UART 상태 전달 · 지도 변경 · 제어권 변경 · 서버 재시작 · 직접 발행."""
    forge = node.create_publisher(String, '/localization/operator_check', 10)
    def forged(**kw):
        d = dict(gate_boot=gate.get('localization_boot'), epoch=gate.get('localization_epoch'), pose_stamp_ns=gate.get('localization_pose_stamp'),
                 map_digest=gate.get('localization_map_digest'))
        d.update(kw); wait(lambda: forge.get_subscription_count() >= 1, 5); forge.publish(String(data=json.dumps(d)))
    load(ids['A']); check('U0_confirmed', until(lambda: st_() == 'CONFIRMED', 120), brief())
    if safety().get('latched'): reset()
    check('U0_safety_normal_driver_ok', until(lambda: safe_fresh() and uart_ok() is True and link().get('state') == 'ok', 20), (safety(), onboard().get('uart'), link()))
    check('U0_gate_checks_map', gate.get('localization_map_required') is True and gate.get('localization_map_digest') and (loc().get('inputs') or {}).get('map_ok') is True,
          (gate.get('localization_map_digest'), loc().get('inputs')))
    base('MCU_NOT_READY')
    check('U1_driver_fault_latches', until(lambda: why_latched('base:MCU_NOT_READY'), 10), safety())
    check('U1_server_shows_driver_fault', until(lambda: uart_ok() is False and link().get('state') == 'wait' and 'MCU_NOT_READY' in link().get('text', ''), 10), link())
    r = refused_mission('u1', (3.0, 1.0)); check('U1_mission_refused', r[0], r)
    r = reset(); check('U1_reset_refused', r is not None and r[0] is False, r)
    base('OK')
    check('U2_driver_ok_alone_keeps_latch', until(lambda: uart_ok() is True, 10) and never(lambda: safety().get('latched') is not True, 4), safety())
    r = reset(); check('U2_operator_reset_accepted', r is not None and r[0] is True, r)
    until(safe_fresh, 20)
    # 3 입력 단절 + 드라이버 이상 → 눈 확인 대기
    t0 = outage('U3'); base('INHIBITED TEST'); time.sleep(2); recover('U3')
    check('U3_waits_for_eye', until(waiting_eye, 180) and good(pose_err(None)), brief())
    check('U3_no_session_while_driver_bad', recovery().get('session_id') is None, recovery())
    bad_body = dict(eye_check_body(), session_id='0' * 20, map_version_id=ids['A'])   # 세션이 없을 때도 지도는 현재 것으로 → 드라이버 사유까지 도달
    s, d = nav_call(bad_body); check('U3_check_refused_driver_not_ready', s == 409 and code(d)[0] == 'driver_not_ready', (s, code(d)))
    base('OK')
    check('U3_session_offered_after_driver_ok', until(lambda: waiting_eye() and recovery().get('session_id'), 30), recovery())
    old = eye_check_body()
    base('MCU_NOT_READY'); until(lambda: uart_ok() is False, 10); time.sleep(1); base('OK')
    until(lambda: waiting_eye() and recovery().get('session_id'), 30)
    s, d = nav_call(old); check('U3_check_from_before_driver_fault_refused', s == 409 and code(d)[0] == 'recovery_session_changed', (s, code(d)))
    (OUT / 'drop_base_state').write_text('')
    check('U4_driver_silence_is_not_ok', until(lambda: uart_ok() is False, 10), onboard().get('uart'))
    s, d = nav_call(dict(eye_check_body(), session_id='0' * 20, map_version_id=ids['A'])); check('U4_check_refused_while_driver_silent', s == 409 and code(d)[0] == 'driver_not_ready', (s, code(d)))
    (OUT / 'drop_base_state').unlink()
    until(lambda: waiting_eye() and recovery().get('session_id'), 30)
    # 5 제어권 변경: 이전 회차의 요청
    body = eye_check_body(); e1 = lease()
    api('POST', '/robots/limo/lock', body={'action': 'release', 'epoch': e1}); e2 = lease()
    s, d = api('POST', '/robots/limo/navigation', 'operator', dict(body, epoch=e1)); check('U5_request_with_previous_lease_refused', e2 != e1 and s == 409 and code(d)[0] == 'lease_required', (e1, e2, s, code(d)))
    # 6 서버 재시작(확인 대기 중)
    boot_before = api('GET', '/robots/limo', 'viewer')[1]
    server_restart()
    check('U6_server_back', wait(lambda: robot().get('online') and robot().get('reconciled'), 60, 0.5), robot().get('online'))
    check('U6_safety_still_latched_gate_invalid', never(lambda: safety().get('latched') is False or gate.get('localization') == 'VALID', 8), (safety(), gate.get('localization')))
    r = refused_mission('u6', (3.0, 1.0)); check('U6_mission_refused_after_server_restart', r[0], r)
    # 7 지도 변경(확인 대기 중)
    check('U7_waiting_again', until(lambda: waiting_eye() and recovery().get('session_id'), 180), brief())
    body = eye_check_body(); seen = dict(gate_boot=gate.get('localization_boot'), epoch=gate.get('localization_epoch'), pose_stamp_ns=gate.get('localization_pose_stamp'), map_digest=gate.get('localization_map_digest'))
    forged(map_digest='0' * 20); check('U7_forged_check_with_wrong_map_ignored_by_gate', never(lambda: gate.get('localization') == 'VALID', 4), gate)
    forged(map_digest=None); check('U7_forged_check_without_map_ignored_by_gate', never(lambda: gate.get('localization') == 'VALID', 4), gate)
    load(ids['B'])
    check('U7_gate_drops_evidence_on_map_change', until(lambda: gate.get('localization_map_digest') not in (None, seen['map_digest']) and gate.get('localization_pose_stamp') != seen['pose_stamp_ns'], 40), gate)
    s, d = nav_call(body); check('U7_check_for_previous_map_refused', s == 409 and code(d)[0] == 'map_version_mismatch', (s, code(d)))
    forged(**seen); check('U7_replayed_gate_check_after_map_change_ignored', never(lambda: gate.get('localization') == 'VALID', 4), gate)
    # 8 직접 발행의 한계 측정(SROS2 없음): 같은 도메인의 참여자가 지금 값을 읽어 그대로 보내면?
    load(ids['A'])
    check('U8_waiting_again', until(lambda: waiting_eye() and recovery().get('session_id'), 180), brief())
    forged(); opened = bool(until(lambda: gate.get('localization') == 'VALID', 8))
    info['U8_unauthenticated_direct_operator_check_unlocks_gate'] = opened
    print('INFO U8 (limitation) forged operator_check with live values -> gate VALID =', opened, flush=True)
    check('U8_safety_latch_not_released_by_forgery_alone', safety().get('latched') is True, safety())
    # 9 서버 재시작(임무 주행 중)
    until(lambda: st_() == 'CONFIRMED', 20)
    r = reset(); check('U9_operator_reset', r is not None and r[0] is True, r)
    until(safe_fresh, 20)
    def exe():
        ex = (robot().get('state') or {}).get('execution') or {}
        g = ex.get('nav2_goals') or {}
        return dict(active=ex.get('active'), known=g.get('known'), publishers=g.get('publishers'), active_count=g.get('active_count'), age_s=g.get('age_s'))
    s, d = mission(5.2, 4.2, 'u9'); mid = d.get('mission_id')
    if not mid:                                                  # 첫 거부는 그대로 기록하고, 원인 확인 뒤 한 번 더 요청한다
        info['U9_first_refusal'] = dict(status=s, code=code(d), execution=exe())
        print('INFO U9 first mission refused', info['U9_first_refusal'], flush=True)
        trace = []
        for _ in range(20):
            time.sleep(1); trace.append(exe())
        info['U9_execution_trace'] = trace
        print('INFO U9 execution trace', trace[0], trace[-1], flush=True)
        s, d = mission(5.2, 4.2, 'u9-retry'); mid = d.get('mission_id')
    running = bool(mid) and bool(until(lambda: len(moving_since(time.monotonic() - 2)) > 5, 40)); check('U9_mission_running', running, (s, code(d), exe()))
    if not running:
        check('U9_server_loss_during_motion', False, 'NOT_EXERCISED: no running mission')
        return
    t0 = time.monotonic(); stop('server')
    ev = stop_evidence(t0, 20); info['U9_server_loss_stop'] = ev
    check('U9_output_stops_after_server_loss', ev['quiet_tail'], ev)
    start('server', SERVER_CMD, SENV)
    wait(lambda: robot().get('online') and robot().get('reconciled'), 60, 0.5)
    t1 = time.monotonic()
    check('U9_no_resume_after_server_restart', never(lambda: moving_since(t1), 12), (len(moving_since(t1)), mid and mstatus(mid), safety()))
    info['U9_after'] = dict(mission=mid and mstatus(mid), safety=safety())


def scen_F():
    """Claude-03의 Agent(loc_v2, 재검증 없음)와 관문. 닮은 위치를 입력하면 AMCL 확정 기준은 통과한다(거짓 확정)."""
    twin = (4.5, 2.8, 0.3 - math.pi)
    load(ids['A']); until(lambda: st_() == 'WAIT_INITIAL_POSE', 60)
    nav_call({'action': 'INITIAL_POSE', 'x': 1.5, 'y': 1.2, 'yaw': 0.3}); check('F_pre_confirmed', until(lambda: st_() == 'CONFIRMED', 90), brief())
    t0 = outage('F'); time.sleep(2); drop(False)
    check('F_still_invalid', until(lambda: gate.get('localization') == 'INVALID' and gate.get('ok') is True, 15), brief())
    time.sleep(4)
    nav_call({'action': 'INITIAL_POSE', 'x': twin[0], 'y': twin[1], 'yaw': twin[2]})
    got = until(waiting_eye, 90)
    check('F_false_pose_passes_amcl_confirm_but_gate_waits_for_eye', got and not good(pose_err(None)) and gate.get('localization') == 'INVALID', brief())
    check('F_stays_invalid_without_eye_check', never(lambda: gate.get('localization') != 'INVALID' or st_() == 'CONFIRMED', 30), brief())
    r = reset(); check('F_reset_refused', r is not None and r[0] is False, r)
    r = refused_mission('f', (2.5, 1.2)); check('F_mission_refused', r[0], r)
    check('F_no_motion', quiet(t0 + 3), len(moving_since(t0 + 3)))


try:
    subprocess.run(['python3', '-s', str(B / 'scripts/web_mapping_tokens.py'), 'issue', str(TOK), 'limo', '60'], check=True, capture_output=True)
    sys.path.insert(0, str(B / 'server'))
    start('world', ['python3', '-s', '-u', str(OUT / 'snapshot/mock_world.py'), str(OUT)])
    start('stack', ['ros2', 'launch', str(BUNDLE / 'launch/light_navigation.launch.py'), 'start_sensors:=false', 'camera:=false'])
    from fleet_server.map_registry import MapRegistry
    reg = MapRegistry(str(TOK / 'data/map_registry.db'), str(TOK / 'data/map_store'))
    reg.create_facility('lab', 'lab'); reg.create_building('b1', 'lab', 'b1'); reg.create_floor('f1', 'b1', 'L1')
    ids = {}
    other = MW.box(0.0, 0.0, 6.0, 5.0) + MW.box(1.2, 1.0, 1.6, 4.0) + MW.box(4.4, 2.5, 5.4, 2.9) + [((3.0, 0.0), (3.0, 1.8))]
    for kind, args in (('A', {}),) + ((('B', dict(segments=other, bounds=(6.0, 5.0))),) if SCEN in ('A', 'U') else ()):
        y, p, _ = worlds.make_map(MW, **args)
        r = reg.register_map_bundle(floor_id='f1', label='sel-' + kind, yaml_bytes=y, pgm_bytes=p, posegraph_bytes=None, posegraph_data_bytes=None,
                                    source_mode='SLAM_LIVE_SNAPSHOT', actor='test', actor_role='agent')
        ids[kind] = r.get('map_version_id') or (r.get('map_version') or {}).get('map_version_id')
    reg.close()
    SERVER_CMD[:] = ['python3', '-s', '-u', '-m', 'fleet_server', 'serve', '--data-dir', str(TOK / 'data'), '--port', '18521', '--bind', '127.0.0.1',
                     '--onboard-navigation', '--onboard-navigation-unverified-maps',
                     '--onboard-locked-mapping', '--onboard-profile-switching']      # [d31] 통합 서버 한 대 구성
    start('server', SERVER_CMD, SENV)
    time.sleep(2)
    start('agent', ['python3', '-u', '-m', 'limo_robot_agent.agent_node', '--ros-args', '-p', 'server_url:=http://127.0.0.1:18521',
                    '-p', f'token_file:={TOK}/secrets/agent-limo.token', '-p', 'robot_id:=limo', '-p', 'mode:=real', '-p', 'simulated:=false',
                    '-p', 'allow_missions:=false', '-p', 'onboard_navigation:=true', '-p', f'state_dir:={T}/agent_state'], AENV)
    up = wait(lambda: robot().get('online') and robot().get('reconciled') and (robot().get('agent') or {}).get('navigation_profile') == 'onboard_nav'
              and (safety().get('age_s', 9) < 1.0) and gate.get('localization') == 'VALID', 90, 0.5)
    # 기동 경합: 안전 노드가 관문의 첫 알림(STARTING)보다 먼저 NORMAL이 되면 'localization:INVALID'로 래치한다(닫는 방향).
    # 실제 운용 절차대로 운용자 해제를 한 번 하고, 있었던 사실을 기록한다.
    if safety().get('latched'):
        info['startup_latch'] = safety().get('reason')
        print('INFO startup latch:', info['startup_latch'], flush=True)
        if info['startup_latch'] == 'localization:INVALID':
            info['startup_reset'] = reset()
    if len(scan_rx) > 2:
        info['startup_scan'] = dict(n=len(scan_rx), max_gap_s=round(max(b[0] - a[0] for a, b in zip(scan_rx, scan_rx[1:])), 3), max_header_age_s=round(max(a for _, a in scan_rx), 3))
        print('INFO startup scan (observer node)', info['startup_scan'], 'loadavg', os.getloadavg(), flush=True)
    check('ready', up and until(safe_fresh, 15), (safety(), gate.get('localization'), info.get('startup_latch')))
    {'A': scen_A, 'SYM': scen_SYM, 'COR': scen_COR, 'F': scen_F, 'G': scen_G, 'U': scen_U}[SCEN]()
    rows = [r.split(',') for r in (OUT / 'world.csv').read_text().splitlines()]
    check('no_collision_in_model', not [r for r in rows if len(r) > 1 and r[1] in ('COLLISION', 'LOW_COLLISION')], '')
    check('no_motor_topic_publisher', node.count_publishers('/cmd_vel') == 0, node.count_publishers('/cmd_vel'))
except Exception as exc:
    import traceback; traceback.print_exc(); check('harness_exception', False, repr(exc))
finally:
    for n in ('agent', 'stack', 'world', 'server'):
        stop(n)
    for p in Path('/proc').iterdir():                       # 전용 PID 이름공간 안에서만 보인다
        if p.name.isdigit():
            try:
                c = (p / 'cmdline').read_bytes()
                if b'/map_server\x00' in c or b'/amcl\x00' in c: os.kill(int(p.name), signal.SIGTERM)
            except (OSError, ProcessLookupError):
                pass
    (OUT / 'result.json').write_text(json.dumps(dict(scenario=SCEN, results=res, info=info), ensure_ascii=False, indent=1, default=str))
    n = sum(ok for _, ok, _ in res)
    print('SUMMARY %s %d/%d' % (SCEN, n, len(res)), flush=True)
    os._exit(0 if n == len(res) else 1)
