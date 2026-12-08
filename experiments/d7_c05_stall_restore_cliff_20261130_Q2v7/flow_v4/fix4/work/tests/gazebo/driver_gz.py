"""D5 Gazebo 통합 드라이버(Local ns). 시나리오 map: 자동 맵핑 START·PAUSE·SAVE·RESUME·STOP, nav: 저장 지도 재로드·AMCL·위치 확정·목표·취소.
이동 판정은 Edge 쪽 관측 파일(GT, Safety Gate 출력)로 한다. 결과 $OUT/result_<scenario>.json."""
import hashlib
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'vnet'))
OUT, SCEN = sys.argv[1], sys.argv[2]
sys.argv = [sys.argv[0], OUT, SCEN]                # vnet 드라이버 모듈이 같은 인자를 읽는다
import driver as base                               # noqa: E402


def rows(name, since=0.0):
    out = []
    try:
        for line in open(os.path.join(OUT, name + '.csv')):
            v = [float(x) for x in line.strip().split(',')]
            if v[0] >= since:
                out.append(v)
    except (OSError, ValueError):
        pass
    return out


class G(base.D):
    def nonzero(self, since=0.0, until=1e12, source='locked'):
        return [(r[0], r[1], r[2]) for r in rows(source, since) if r[0] <= until and (abs(r[1]) > 1e-4 or abs(r[2]) > 1e-4)]

    def gt(self):
        r = rows('gt')
        return r[-1][1:] if r else None

    def travelled(self, since):
        r = rows('gt', since)
        return sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(r, r[1:]))

    def known_cells(self):
        m = self.map
        return 0 if m is None else int((np.asarray(m.data) >= 0).sum())

    def gate_latches(self, since):
        out = set()
        try:
            for line in open(os.path.join(OUT, 'gate_status.csv')):
                t, js = line.rstrip('\n').split('\t', 1)
                if float(t) >= since:
                    d = json.loads(js)
                    if d.get('state') not in (None, 'NORMAL'):
                        out.add('%s:%s' % (d.get('state'), d.get('fault_reason') or d.get('reason')))
        except (OSError, ValueError):
            pass
        return sorted(out)[:8]

    def mapping(self, action, want=None, timeout=20):
        self.operator(op='mapping', action=action)
        ok = self.until(lambda: self.gate['mapping'] == want, timeout) if want else True
        return ok

    def save(self, name):
        n = len(self.events)
        self.operator(op='save', name=name)
        self.until(lambda: any(e.get('type') in ('save_result', 'save_rejected') for e in self.events[n:]), 20)
        return next((e for e in self.events[n:] if e.get('type') in ('save_result', 'save_rejected')), None)

    def goal_ahead(self, dist):
        x, y, yaw = self.gate['localization']['pose']
        return x + dist * math.cos(yaw), y + dist * math.sin(yaw)


def scen_map(d):
    d.spin(3.0)
    d.check('gazebo_gt_and_gate_observed', d.gt() is not None and rows('locked'), (d.gt(), d.gate_latches(0)))
    t0 = time.time()
    d.spin(2.0)
    d.check('no_motion_before_arm', not d.nonzero(since=t0), len(d.nonzero(since=t0)))
    d.dump_map('map_start')
    d.arm()
    attempts = []
    for dist in (0.6, 0.45, 0.3, -0.3):
        x, y = d.goal_ahead(dist)
        rid = d.goal(x, y, yaw=d.gate['localization']['pose'][2])
        o = d.outcome(rid, timeout=45)
        attempts.append((dist, o))
        if o[0] != 'REJECTED':
            break
    d.check('operator_goal_via_edge_succeeded', attempts[-1][1][0] == 'SUCCEEDED', (attempts, d.gate_latches(t0), d.gt()))
    # 자동 맵핑
    d.until(lambda: d.gate['armed'], 3)
    if not d.gate['armed']:
        d.arm()
    start_cells, ts = d.known_cells(), time.time()
    d.check('mapping_start_running', d.mapping('start', 'RUNNING', 5), d.gate['mapping'])
    samples = []
    while time.time() - ts < float(os.environ.get('D5_EXPLORE_S', '120')):
        d.spin(5.0)
        samples.append((round(time.time() - ts), d.known_cells(), round(d.travelled(ts), 2), d.gate['mapping'],
                        d.gate['armed'], d.gate['state'], d.gate['last_invalidation']))
    frontier = {k: v for k, v in d.results.items() if k.startswith('frontier-')}
    outcomes = [v[-1] for v in frontier.values()]
    d.check('frontier_goals_through_gate', any(o == 'SUCCEEDED' for o, _ in outcomes),
            {k: sum(1 for o, c in outcomes if (o + ':' + c) == k) for k in {o + ':' + c for o, c in outcomes}})
    grown = d.known_cells() - start_cells
    d.check('map_grew_while_exploring', grown > 500 and d.travelled(ts) > 0.5,
            {'known_start': start_cells, 'known_end': d.known_cells(), 'gt_distance_m': round(d.travelled(ts), 2), 'latches': d.gate_latches(ts)})
    json.dump(samples, open(os.path.join(OUT, 'explore_samples.json'), 'w'))
    d.dump_map('map_explored')
    # PAUSE: 접수와 실제 정지 구분
    if d.gate['mapping'] != 'RUNNING':
        d.arm(expect=False)
        d.until(lambda: d.gate['armed'], 8)
        d.mapping('start', 'RUNNING', 5)
        d.spin(8.0)
    tp = time.time()
    early = None
    d.operator(op='mapping', action='pause')
    d.until(lambda: d.gate['mapping'] in ('PAUSE_REQUESTED', 'PAUSED'), 3)
    early = d.gate['mapping']
    paused = d.until(lambda: d.gate['mapping'] == 'PAUSED', 20)
    d.check('pause_request_then_paused_with_stationary_evidence', paused, (early, d.gate['mapping'], d.gate.get('motion'), time.time() - tp))
    t1 = time.time()
    d.spin(4.0)
    d.check('no_motion_while_paused', not d.nonzero(since=t1) and d.travelled(t1) < 0.02, (len(d.nonzero(since=t1)), d.travelled(t1)))
    r = d.save('d5_pause_map')
    d.check('save_while_paused_ok', bool(r) and r.get('type') == 'save_result' and r.get('ok'), r)
    r = d.save('d5_pause_map')
    d.check('save_does_not_overwrite', bool(r) and r.get('code') == 'SAVE_TARGET_EXISTS', r)
    if not d.gate['armed']:
        d.arm()
    d.check('resume_running', d.mapping('resume', 'RUNNING', 5), (d.gate['mapping'], d.events[-3:]))
    t2 = time.time()
    moved = d.until(lambda: d.travelled(t2) > 0.15, 40)
    d.check('moves_again_after_resume', moved, (round(d.travelled(t2), 2), d.gate_latches(t2), list(d.results.items())[-3:]))
    # Safety 래치가 맵핑을 자동 일시정지했을 수 있다. 판정 기준은 '요청 시점의 맵핑 상태'다(g03: PAUSED에서 저장 허용이 정상).
    state = d.gate['mapping']
    r = d.save('d5_running_map')
    if state == 'RUNNING':
        d.check('save_rejected_while_running', bool(r) and r.get('type') == 'save_rejected', (state, r))
    else:
        d.check('save_policy_matches_mapping_state', state in ('PAUSED', 'STOPPED') and bool(r) and r.get('ok') is True,
                (state, d.gate['last_invalidation'], r and r.get('type')))
    d.check('stop_stopped', d.mapping('stop', 'STOPPED', 20), d.gate['mapping'])
    t3 = time.time()
    d.spin(4.0)
    d.check('no_motion_after_stop', not d.nonzero(since=t3) and d.travelled(t3) < 0.02, (len(d.nonzero(since=t3)), d.travelled(t3)))
    r = d.save('d5_final_map')
    ok = bool(r) and r.get('ok')
    d.check('save_final_ok', ok, r)
    d.operator(op='disarm')
    d.spin(1.5)
    if ok:
        pgm = Path(r['path'] + '.pgm')
        json.dump({'yaml': r['path'] + '.yaml', 'map_id': 'd5gz-map', 'map_version': hashlib.sha256(pgm.read_bytes()).hexdigest()[:16],
                   'pose': d.gate['localization']['pose'], 'start_pose': [0.0, 0.0, 0.0], 'gt': d.gt()},
                  open(os.path.join(OUT, 'saved_map.json'), 'w'))


def scen_nav(d):
    saved = json.load(open(os.path.join(OUT, 'saved_map.json')))
    ok = d.until(lambda: d.gate and d.gate.get('map') and d.gate['central_session'] and d.gate['edge']['boot_id'], 90)
    d.spin(6.0)
    d.check('saved_map_loaded', ok and d.gate['map']['map_id'] == saved['map_id'] and d.gate['map']['live'] is False, d.gate and d.gate['map'])
    unknown_preserved(d)
    d.check('localization_unconfirmed_before_initial_pose', not d.gate['localization']['ok'], d.gate['localization'])
    t0 = time.time()
    rid = d.goal(0.0, 0.0)
    o = d.outcome(rid, timeout=8)
    d.check('goal_rejected_without_localization', o[0] == 'REJECTED' and o[1].startswith('LOCALIZATION_INVALID'), o)
    pub = d.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    x, y, yaw = saved['pose']
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    msg.pose.covariance[0] = msg.pose.covariance[7] = 0.04
    msg.pose.covariance[35] = 0.03
    got = False
    for _ in range(15):
        pub.publish(msg)
        got = d.until(lambda: d.gate['localization']['reason'] == 'UNCONFIRMED', 2.0)
        if got:
            break
    d.check('initial_pose_gives_unconfirmed_state', got, d.gate['localization'])
    o = d.outcome(d.goal(0.0, 0.0), timeout=8)
    d.check('goal_rejected_while_unconfirmed', o == ('REJECTED', 'LOCALIZATION_INVALID:UNCONFIRMED'), o)
    d.operator(op='confirm_localization', map_id='other-map')
    d.spin(1.0)
    d.check('confirm_with_wrong_map_rejected', not d.gate['localization']['ok'], d.gate['localization'])
    d.operator(op='confirm_localization', map_id=saved['map_id'])
    d.check('localization_confirmed', d.until(lambda: d.gate['localization']['ok'], 5), d.gate['localization'])
    d.check('no_motion_during_localization', not d.nonzero(since=t0), len(d.nonzero(since=t0)))
    if not d.until(lambda: not [b for b in d.gate['block_reasons'] if not b.startswith('NOT_ARMED')], 20):
        d.check('ready_after_localization', False, d.gate['block_reasons'])
    d.arm()
    o = d.outcome(d.goal(0.0, 0.0, map_version='stale'), timeout=8)
    d.check('stale_map_version_rejected', o == ('REJECTED', 'MAP_VERSION_MISMATCH'), o)
    attempts = []
    sx, sy = x, y
    # 저장 지도에서 시작점(맵핑을 시작해 지나온 곳) 방향의 목표를 먼 것부터 시도
    for frac in (1.0, 0.7, 0.45, 0.25):
        tx, ty = sx * (1 - frac), sy * (1 - frac)
        if math.hypot(tx - sx, ty - sy) < 0.25:
            continue
        tg = time.time()
        rid = d.goal(tx, ty, yaw=math.atan2(ty - sy, tx - sx))
        o = d.outcome(rid, timeout=60)
        attempts.append(((round(tx, 2), round(ty, 2)), o, round(d.travelled(tg), 2)))
        if o[0] != 'REJECTED':
            break
    d.check('saved_map_goal_succeeded', bool(attempts) and attempts[-1][1][0] == 'SUCCEEDED', (attempts, saved['pose'], d.gate_latches(t0)))
    # 이동 중 취소
    pose = d.gate['localization']['pose']
    rid = d.goal(sx, sy, yaw=0.0)
    tc0 = time.time()
    moving = d.until(lambda: len(d.nonzero(since=tc0)) > 5 or any(o in ('REJECTED', 'ABORTED', 'SUCCEEDED') for o, _ in d.results.get(rid, [])), 25)
    tc = time.time()
    d.cancel_pub.publish(base.String(data=json.dumps({'request_id': rid})))
    o = d.outcome(rid, timeout=12)
    d.spin(2.0)
    last = max((t for t, _, _ in d.nonzero(since=tc)), default=tc)
    d.check('cancel_moving_goal_canceled_and_stopped', o == ('CANCELED', 'USER_CANCEL') and last - tc < 0.6,
            (o, f'{(last - tc) * 1000:.0f} ms', moving, pose))
    d.operator(op='disarm')
    d.spin(1.0)
    json.dump({'pose': d.gate['localization']['pose'], 'gt': d.gt()}, open(os.path.join(OUT, 'nav_end.json'), 'w'))


def loc_error(d, saved):
    """게이트가 보고한 map 자세와 GT(→map) 사이 오차. GT→map 변환 T는 저장 시점 자세 쌍(또는 saved['T'])이다."""
    est, g = d.gate['localization'].get('pose'), d.gt()
    if not est or not g:
        return None                                  # 관측이 없으면 0이 아니라 None(판정에서 실패 처리)
    if 'T' in saved:
        tx, ty, th = saved['T']
    else:
        th = saved['pose'][2] - saved['gt'][2]
        gx, gy = saved['gt'][0], saved['gt'][1]
        tx = saved['pose'][0] - (math.cos(th) * gx - math.sin(th) * gy)
        ty = saved['pose'][1] - (math.sin(th) * gx + math.cos(th) * gy)
    ref = (tx + math.cos(th) * g[0] - math.sin(th) * g[1], ty + math.sin(th) * g[0] + math.cos(th) * g[1], g[2] + th)
    dyaw = math.atan2(math.sin(est[2] - ref[2]), math.cos(est[2] - ref[2]))
    return {'xy_m': round(math.hypot(est[0] - ref[0], est[1] - ref[1]), 3), 'yaw_deg': round(math.degrees(dyaw), 1),
            'est': [round(v, 3) for v in est], 'ref': [round(v, 3) for v in ref]}


XY_TOL = 0.12       # 기존 integrated_nav2 설정의 xy_goal_tolerance. 위치 오차가 이보다 크면 '도착' 판정이 의미를 잃는다.


def unknown_preserved(d):
    """불러온 지도에 미탐색 셀이 남아 있는가. 부분 탐색 지도에서 0개면 미지가 자유로 바뀐 것이다."""
    d.until(lambda: d.map is not None, 10)
    if d.map is None:
        d.check('saved_map_unknown_preserved', False, 'NO_MAP')
        return
    a = np.asarray(d.map.data)
    n = {'unknown': int((a < 0).sum()), 'free': int(((a >= 0) & (a < 25)).sum()), 'occupied': int((a >= 65).sum())}
    d.check('saved_map_unknown_preserved', n['unknown'] > 0, n)


def load_and_confirm(d, saved, before_confirm=None):
    """저장 지도 로드 확인 → 초기 자세 → (선택: before_confirm) → 운영자 확인. 각 전 단계에서 목표가 거부되는지도 본다."""
    ok = d.until(lambda: d.gate and d.gate.get('map') and d.gate['central_session'] and d.gate['edge']['boot_id'], 90)
    d.spin(6.0)
    d.check('saved_map_loaded', ok and d.gate['map']['map_id'] == saved['map_id'] and d.gate['map']['live'] is False, d.gate and d.gate['map'])
    unknown_preserved(d)
    d.check('localization_unconfirmed_before_initial_pose', not d.gate['localization']['ok'], d.gate['localization'])
    o = d.outcome(d.goal(0.0, 0.0), timeout=8)
    d.check('goal_rejected_without_localization', o[0] == 'REJECTED' and o[1].startswith('LOCALIZATION_INVALID'), o)
    pub = d.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    x, y, yaw = saved['pose']
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    msg.pose.covariance[0] = msg.pose.covariance[7] = 0.04
    msg.pose.covariance[35] = 0.03
    got = False
    for _ in range(15):
        pub.publish(msg)
        got = d.until(lambda: d.gate['localization']['reason'] == 'UNCONFIRMED', 2.0)
        if got:
            break
    d.check('initial_pose_gives_unconfirmed_state', got, d.gate['localization'])
    if before_confirm is not None:
        before_confirm()
    d.operator(op='confirm_localization', map_id=saved['map_id'])
    confirmed = d.until(lambda: d.gate['localization']['ok'], 5)
    d.check('localization_confirmed', confirmed, d.gate['localization'])
    return got and confirmed


def ready_to_arm(d, label):
    """차단 사유가 없어질 때까지 기다린 뒤 새 승인. 차단돼 있으면 승인하지 않고 사유를 남긴다(강제 해제 없음)."""
    if d.gate['armed']:
        return True
    clear = d.until(lambda: not [b for b in d.gate['block_reasons'] if not b.startswith('NOT_ARMED')], 20)
    if not clear:
        d.check(label + '_not_blocked', False, (d.gate['block_reasons'], d.gate_latches(0)))
        return False
    return d.arm(expect=False) or d.check(label + '_arm', False, d.gate.get('last_reject'))


def drive_goal(d, saved, label, x, y, timeout=60):
    tg = time.time()
    rid = d.goal(x, y, yaw=math.atan2(y - d.gate['localization']['pose'][1], x - d.gate['localization']['pose'][0]))
    o = d.outcome(rid, timeout=timeout)
    d.spin(2.0)
    info = {'target': (round(x, 2), round(y, 2)), 'outcome': o, 'gt_travel_m': round(d.travelled(tg), 2), 'seconds': round(time.time() - tg, 1),
            'error_after': loc_error(d, saved), 'localization': d.gate['localization'], 'latches': d.gate_latches(tg),
            'invalidation': d.gate.get('last_invalidation')}
    err = info['error_after']
    d.check(label + '_succeeded', o[0] == 'SUCCEEDED', info)
    d.check(label + '_localization_error_within_xy_tolerance', bool(err) and err['xy_m'] <= XY_TOL, err)
    return o[0] == 'SUCCEEDED'


def scen_loc(d):
    """탐색 없이 기존 저장 지도에서: (1) AMCL 위치추정 → (2) 저장 지도 목표(전방·후방) → (3) 이동 중 취소·정지."""
    saved = json.load(open(os.path.join(OUT, 'saved_map.json')))
    t0 = time.time()
    if not load_and_confirm(d, saved):
        return
    d.spin(8.0)
    err = loc_error(d, saved)
    d.check('stage1_stationary_localization_ok', d.gate['localization']['ok'], d.gate['localization'])
    d.check('stage1_stationary_error_within_xy_tolerance', bool(err) and err['xy_m'] <= XY_TOL, err)
    d.check('stage1_no_motion', not d.nonzero(since=t0), len(d.nonzero(since=t0)))
    if not ready_to_arm(d, 'stage2'):
        return
    x, y, yaw = d.gate['localization']['pose']
    ahead = False
    for dist in (0.6, 0.45, 0.3):
        tx, ty = x + dist * math.cos(yaw), y + dist * math.sin(yaw)
        rid_probe = d.goal(tx, ty, yaw=yaw)
        d.until(lambda: d.results.get(rid_probe), 6)
        first = (d.results.get(rid_probe) or [('NONE', '')])[0]
        if first[0] != 'REJECTED':
            tg = time.time()
            o = d.outcome(rid_probe, timeout=60)
            d.spin(2.0)
            e = loc_error(d, saved)
            d.check('stage2_ahead_goal_succeeded', o[0] == 'SUCCEEDED',
                    {'dist': dist, 'outcome': o, 'gt_travel_m': round(d.travelled(tg), 2), 'error_after': e, 'latches': d.gate_latches(tg)})
            d.check('stage2_ahead_error_within_xy_tolerance', bool(e) and e['xy_m'] <= XY_TOL, e)
            ahead = o[0] == 'SUCCEEDED'
            break
        d.check('stage2_ahead_candidate_rejected_%d' % int(dist * 100), False, first)
    # 후방 목표: D3(뒤쪽 목표로 전진 호) 재현 지점. base/o6 프로파일 비교 대상이다.
    behind = ahead and ready_to_arm(d, 'stage2b') and drive_goal(d, saved, 'stage2_behind_goal', saved['pose'][0], saved['pose'][1])
    json.dump({'ahead': ahead, 'behind': bool(behind)}, open(os.path.join(OUT, 'stage2.json'), 'w'))
    # (3) 이동 중 취소
    if not ready_to_arm(d, 'stage3'):
        return
    x, y, yaw = d.gate['localization']['pose']
    tc0 = time.time()
    rid, first = None, ('NONE', '')
    for dist in (0.6, 0.45, -0.5):
        rid = d.goal(x + dist * math.cos(yaw), y + dist * math.sin(yaw), yaw=yaw)
        d.until(lambda: d.results.get(rid), 6)
        first = (d.results.get(rid) or [('NONE', '')])[0]
        if first[0] != 'REJECTED':
            break
    moving = d.until(lambda: d.travelled(tc0) > 0.05 or any(o in ('REJECTED', 'ABORTED', 'SUCCEEDED') for o, _ in d.results.get(rid, [])), 25)
    moved = d.travelled(tc0)
    tc = time.time()
    d.cancel_pub.publish(base.String(data=json.dumps({'request_id': rid})))
    o = d.outcome(rid, timeout=12)
    d.spin(3.0)
    last = max((t for t, _, _ in d.nonzero(since=tc)), default=tc)
    after = d.travelled(tc + 1.0)
    d.check('stage3_robot_was_moving_at_cancel', moving and moved > 0.05, (first, round(moved, 3)))
    d.check('stage3_cancel_confirmed', o == ('CANCELED', 'USER_CANCEL'), o)
    d.check('stage3_command_zero_within_600ms', last - tc < 0.6, f'{(last - tc) * 1000:.0f} ms')
    d.check('stage3_gt_stationary_after_1s', bool(rows('gt', tc + 1.0)) and after < 0.02, round(after, 3))
    d.operator(op='disarm')
    d.spin(1.0)


# [Claude-05 2026-11-30] 위치추정까지만 확인하는 시나리오의 값(실행 전에 확정, 결과에 맞춰 바꾸지 않는다).
LOCONLY_OFFSET_M = 0.15      # 초기 자세를 일부러 어긋나게 하는 거리 [m]. XY_TOL(0.12)보다 커야 '보정됐음'을 구분한다
LOCONLY_OFFSET_DEG = 5.0     # 초기 방향 어긋남 [deg]
LOCONLY_UPDATES = 40         # 정지 상태 AMCL 갱신 요청 횟수(0.5 s 간격)


def scen_loconly(d):
    """저장 지도 불러오기와 위치추정까지만. 승인(arm)·유효한 목표·취소·조이스틱이 없어 로봇은 움직이지 않아야 한다.

    데이터 흐름: 맵핑 단계의 저장 자세(map)를 앞으로 0.15 m, 방향 5° 어긋나게 initialpose로 보냄 → AMCL의
    request_nomotion_update(바퀴 이동 없이 현재 스캔으로 입자 갱신) 반복 → 게이트가 보고한 자세와 GT(→map)의 차이.
    좌표: map [m, rad]. 기준 변환은 저장 시점의 (SLAM 자세, GT) 쌍이라 SLAM 오차는 이 값에 보이지 않는다.
    남는 목표 요청은 위치 확정 전 '거부 확인' 1건뿐이다. 통과해도 지도 VERIFIED나 저장 지도 주행 승인이 아니다."""
    from std_srvs.srv import Empty
    saved = json.load(open(os.path.join(OUT, 'saved_map.json')))
    x, y, yaw = saved['pose']
    shifted = dict(saved, pose=[x + LOCONLY_OFFSET_M * math.cos(yaw), y + LOCONLY_OFFSET_M * math.sin(yaw),
                                yaw + math.radians(LOCONLY_OFFSET_DEG)])
    cli = d.create_client(Empty, '/request_nomotion_update')
    record = {'offset_m': LOCONLY_OFFSET_M, 'offset_deg': LOCONLY_OFFSET_DEG, 'updates_answered': 0}

    def converge():
        d.spin(1.0)
        record['error_before'] = loc_error(d, saved)
        if cli.wait_for_service(timeout_sec=10.0):
            for _ in range(LOCONLY_UPDATES):
                f = cli.call_async(Empty.Request())
                if d.until(f.done, 3.0):
                    record['updates_answered'] += 1
                d.spin(0.5)
        d.check('nomotion_updates_answered', record['updates_answered'] >= LOCONLY_UPDATES // 2, record['updates_answered'])

    t0 = time.time()
    confirmed = load_and_confirm(d, shifted, before_confirm=converge)
    d.spin(5.0)
    err = loc_error(d, saved)
    record.update(confirmed=bool(confirmed), error_after=err, pose=d.gate['localization'].get('pose'), gt=d.gt())
    d.check('stationary_localization_ok', d.gate['localization']['ok'], d.gate['localization'])
    d.check('stationary_error_within_xy_tolerance', bool(err) and err['xy_m'] <= XY_TOL,
            {'before': record.get('error_before'), 'after': err})
    d.check('never_armed', not d.gate['armed'], d.gate['armed'])
    d.check('no_motion_in_localization_only', not d.nonzero(since=t0) and d.travelled(t0) < 0.02,
            (len(d.nonzero(since=t0)), d.travelled(t0)))
    json.dump(record, open(os.path.join(OUT, 'loconly_end.json'), 'w'), ensure_ascii=False, indent=1)


# [Claude-05 2026-11-30] D5_RECORD=1: 맵핑 시나리오 동안 Central 도메인의 /tf(map→odom, odom→base)·게이트 상태·지도를 기록한다.
# 구독만 하며 드라이버가 끝나거나 TERM을 받으면 SIGINT로 bag을 닫는다.
def start_central_record():
    if SCEN != 'map' or os.environ.get('D5_RECORD') != '1':
        return None
    import signal
    import subprocess
    log = open(os.path.join(OUT, 'bag_central.log'), 'w')
    proc = subprocess.Popen(['ros2', 'bag', 'record', '-o', os.path.join(OUT, 'bag_central'), '/clock', '/tf', '/tf_static',
                             '/d5/gate/status', '/scan_slam', '/map'], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    def on_term(*_):
        stop_central_record(proc)
        sys.exit(143)
    signal.signal(signal.SIGTERM, on_term)
    return proc


def stop_central_record(proc):
    if proc is None or proc.poll() is not None:
        return
    import signal
    import subprocess
    try:
        os.killpg(proc.pid, signal.SIGINT)
        proc.wait(timeout=10)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait(timeout=5)


def main():
    recorder = start_central_record()
    rclpy.init()
    d = G()
    try:
        if SCEN == 'map':
            if d.ready(120):
                scen_map(d)
        elif SCEN == 'nav':
            scen_nav(d)
        elif SCEN == 'loc':
            scen_loc(d)
        elif SCEN == 'loconly':
            scen_loconly(d)
    except Exception as exc:
        import traceback
        traceback.print_exc()
        d.check('driver_completed', False, repr(exc))
    if recorder is not None:
        d.check('central_record_running_until_end', recorder.poll() is None, recorder.poll())
        stop_central_record(recorder)
    summary = {s: sum(c['status'] == s for c in d.checks) for s in ('PASS', 'FAIL')}
    json.dump({'scenario': SCEN, 'summary': summary, 'checks': d.checks, 'results': d.results},
              open(os.path.join(OUT, f'result_{SCEN}.json'), 'w'), ensure_ascii=False, indent=1)
    print('D5_GAZEBO', SCEN, summary, flush=True)
    d.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if d.checks and not summary['FAIL'] else 1)


if __name__ == '__main__':
    main()
