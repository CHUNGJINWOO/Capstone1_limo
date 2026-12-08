"""D5 Gazebo 통합 드라이버(Local ns). 시나리오 map: 자동 맵핑 START·PAUSE·SAVE·RESUME·STOP, nav: 저장 지도 재로드·AMCL·위치 확정·목표·취소.
이동 판정은 Edge 쪽 관측 파일(GT, Safety Gate 출력)로 한다. 결과 $OUT/result_<scenario>.json."""
import hashlib
import json
import math
import os
import re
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
# 판정(실행 전 고정): xy 오차 ≤ XY_TOL(기존 도착 허용 거리), 방향 오차 < 주입한 어긋남(5°)이고 보정 전보다 작을 것
# (방향 허용 기준이 설정에 없어, 주입한 오차를 줄였는지만 본다). 기준 좌표를 확인할 수 없으면 UNCERTAIN(위치 판정 없음).


def scen_loconly(d):
    """저장 지도 불러오기와 위치추정까지만. 승인(arm)·유효한 목표·취소·조이스틱이 없어 로봇은 움직이지 않아야 한다.

    데이터 흐름: 맵핑 단계의 저장 자세(map)를 앞으로 0.15 m, 방향 5° 어긋나게 initialpose로 보냄 → AMCL의
    request_nomotion_update(바퀴 이동 없이 현재 스캔으로 입자 갱신) 반복 → 게이트가 보고한 자세와 GT(→map)의 차이.
    좌표: map [m, rad]. 기준 변환은 저장 시점의 (SLAM 자세, GT) 쌍이라 SLAM 오차는 이 값에 보이지 않는다.
    남는 목표 요청은 위치 확정 전 '거부 확인' 1건뿐이다. 통과해도 지도 VERIFIED나 저장 지도 주행 승인이 아니다."""
    from std_srvs.srv import Empty
    saved = json.load(open(os.path.join(OUT, 'saved_map.json')))
    align = saved.get('start_alignment') or {}
    if not (saved.get('source_run') and saved.get('T') == [0.0, 0.0, 0.0] and align.get('ok') is True):
        # 저장 시점의 게이트 자세를 참값처럼 쓰는 경로(D5_STAGE=full)나 원점 일치를 확인 못 한 지도는 판정하지 않는다.
        d.check('reference_start_alignment_verified', False, 'UNCERTAIN: %s' % (align or 'D5_STAGE=loc 원본 기준 없음'))
        json.dump({'verdict': 'UNCERTAIN', 'start_alignment': align}, open(os.path.join(OUT, 'loconly_end.json'), 'w'))
        return
    d.check('reference_start_alignment_verified', True, align)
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
    before = record.get('error_before') or {}
    d.check('stationary_yaw_error_reduced_below_offset',
            bool(err) and bool(before) and abs(err['yaw_deg']) < LOCONLY_OFFSET_DEG and abs(err['yaw_deg']) < abs(before['yaw_deg']),
            {'before': before.get('yaw_deg'), 'after': err and err['yaw_deg']})
    d.check('never_armed', not d.gate['armed'], d.gate['armed'])
    d.check('no_motion_in_localization_only', not d.nonzero(since=t0) and d.travelled(t0) < 0.02,
            (len(d.nonzero(since=t0)), d.travelled(t0)))
    json.dump(record, open(os.path.join(OUT, 'loconly_end.json'), 'w'), ensure_ascii=False, indent=1)


# [Claude-05 2026-11-30] 통합 Smoke S3: Fleet 웹 API(서버 --central-goal-gate + distributed_adapter) → Central 게이트 → Gazebo.
# 판정값(실행 전 고정): 정지 확인 구간 속도 비영 0·참값 이동 < 0.02 m, 취소 뒤 마지막 비영 ≤ 1.5 s(vnet fleet 시험 값),
# 링크 끊김 뒤 마지막 비영 ≤ 0.8 s(vnet scen_fault 상한), 복구 뒤 비영 0(자동 재구동 없음). 이동 양성 대조를 각 정지 앞에 둔다.
# 링크 끊김은 실행기가 central_net 프로세스를 SIGSTOP한 모사다(실제 네트워크 단절 아님). SROS2·Watchdog 없음.
# 저장 지도 주행·저장 지도 arm 없음. 목표는 실시간 SLAM 지도에서 취소용 1건, 링크 끊김 이동용 1건.
S3_CANCEL_STOP_S = 1.5
S3_LINK_STOP_S = 0.8
S3_LEASE_TTL_S = 300          # 서버 Lease 상한(ownership.LEASE_MAX_TTL). 시나리오가 길어질 수 있어 단계마다 갱신한다


def s3_renew(d, f, label):
    """단계 시작 전에 관리자 Lease를 갱신한다. 실패하면 점검에 남기고 False(이후 단계의 거부를 원인과 구분하기 위해)."""
    st, r = f.api('POST', '/robots/limo/lock', 'admin', {'action': 'renew', 'ttl_s': S3_LEASE_TTL_S})
    if st != 200:
        d.check('lease_renew_' + label, False, (st, r))
    return st == 200


def s3_abort(d, f, why):
    """Lease·arm을 얻지 못하면 더 진행하지 않는다. 정지 방향 요청(disarm, Lease 불필요)을 보내고 시나리오를 끝낸다."""
    st, r = f.op('disarm', None, timeout=10)
    d.check('scenario_aborted_' + why, False, ('disarm', st, r))


def s3_arm(d, f, lease, label):
    """게이트가 승인 상태가 아니면 웹 API로 다시 승인한다(자동 재개가 아니라 새 운영자 요청). 실패하면 중단."""
    if (d.gate or {}).get('armed'):
        return True
    st, r = f.op('arm', lease)
    if r.get('status') == 'SUCCEEDED' and d.until(lambda: (d.gate or {}).get('armed'), 8):
        return True
    d.check('rearm_' + label, False, (st, r))
    s3_abort(d, f, 'arm_' + label)
    return False


def s3_ready(d, f, lease, label, arm=True):
    """단계 시작: Lease 갱신, 필요하면 재승인. 하나라도 실패하면 False(호출부는 바로 끝낸다)."""
    if not s3_renew(d, f, label):
        s3_abort(d, f, 'lease_' + label)
        return False
    return s3_arm(d, f, lease, label) if arm else True


def s3_save(f, lease, name, floor_id, timeout=60):
    """저장 요청. Fleet.op(name, ...)는 첫 인자가 요청 종류라 저장 이름(name)을 함께 넘길 수 없어 API를 직접 부른다."""
    st, r = f.api('POST', '/robots/limo/distributed-op', 'admin',
                  {'op': 'save', 'lease_epoch': lease['epoch'], 'name': name, 'floor_id': floor_id})
    if st != 202:
        return st, r
    cid = r['command_id']
    done = f.wait(lambda: (lambda c: c if c.get('status') in ('SUCCEEDED', 'FAILED', 'REJECTED', 'EXPIRED') else None)(
        f.api('GET', '/robots/limo/distributed-op/%s' % cid, 'admin')[1]), timeout)
    return st, done or {'status': 'TIMEOUT'}


def s3_ctl(d, name):
    """실행기에 central_net 정지/재개를 요청하고, 실행기가 적은 실제 시각(벽시각)을 돌려준다."""
    ctl = os.path.join(OUT, 'ctl')
    open(os.path.join(ctl, name), 'x').close()
    done = os.path.join(ctl, name + '.done')
    if not d.until(lambda: os.path.exists(done) and os.path.getsize(done) > 0, 5):
        return None
    return float(open(done).read().strip())


def s3_still(d, label, since, travel=0.02):
    d.spin(4.0)
    d.check(label, not d.nonzero(since=since) and d.travelled(since) < travel,
            {'nonzero': len(d.nonzero(since=since)), 'gt_travel_m': round(d.travelled(since), 4)})


def s3_goal(d, f, lease, key):
    """게이트 자세 기준 앞·뒤 후보를 순서대로 시도해, 수락돼 움직이기 시작한 임무 하나를 돌려준다(최대 3건 시도)."""
    tried = []
    for i, dist in enumerate((0.8, 0.5, -0.6)):
        x, y, yaw = d.gate['localization']['pose']
        t0 = time.time()
        st, m = f.mission(x + dist * math.cos(yaw), y + dist * math.sin(yaw), lease, '%s-%d' % (key, i))
        mid = m.get('mission_id')
        if mid and d.until(lambda: len(d.nonzero(since=t0)) > 8 or f.status(mid).get('status') in
                           ('SUCCEEDED', 'FAILED', 'CANCELED', 'REJECTED', 'EXPIRED', 'RECONCILIATION_REQUIRED'), 25) \
                and len(d.nonzero(since=t0)) > 8 and f.status(mid).get('status') not in ('SUCCEEDED', 'FAILED', 'CANCELED', 'REJECTED'):
            return mid, tried
        tried.append((dist, st, mid and f.status(mid).get('status'), mid and f.status(mid).get('detail', '')[:120]))
    return None, tried


def scen_webmap(d):
    import fleet_scenario
    f = fleet_scenario.Fleet(d, OUT)
    try:
        dist = lambda: (f.robot().get('distributed') or {})
        gmap = lambda: (dist().get('goal_gate') or {}).get('mapping')
        view = f.wait(lambda: (lambda v: v if v.get('central') == 'ONLINE' and v.get('edge') == 'ONLINE' else None)(dist()), 60)
        d.check('fleet_distributed_view_online', bool(view), view and view.get('block_reasons'))
        if not view:
            return
        t0 = time.time()
        d.spin(2.0)
        d.check('motion_not_allowed_before_arm', dist().get('motion_allowed') is False and not d.nonzero(since=t0), dist().get('block_reasons'))
        reg = [('/map-registry/facilities', {'facility_id': 'f-s3', 'name': 's3'}),
               ('/map-registry/buildings', {'building_id': 'b-s3', 'facility_id': 'f-s3', 'name': 's3'}),
               ('/map-registry/floors', {'floor_id': 'floor-s3', 'building_id': 'b-s3', 'level_name': 'L1'})]
        made = [f.api('POST', path, 'admin', body)[0] for path, body in reg]
        d.check('registry_floor_created', all(s == 201 for s in made), made)
        st, lease = f.api('POST', '/robots/limo/lock', 'admin', {'action': 'acquire', 'ttl_s': S3_LEASE_TTL_S})
        lease = lease.get('lease', lease)
        if not d.check('lease_acquired', st == 200 and bool(lease.get('epoch')), (st, lease)):
            return                                          # Lease 없이는 이동을 여는 요청이 없다(방향: 멈춤)
        t0 = time.time()
        st, r = f.op('arm', lease)
        if not d.check('arm_via_web_api', r.get('status') == 'SUCCEEDED', (st, r)):
            s3_abort(d, f, 'arm_first')
            return
        d.spin(2.0)
        d.check('arm_alone_causes_no_motion', not d.nonzero(since=t0), len(d.nonzero(since=t0)))
        t0 = time.time()
        st, r = f.op('mapping_start', lease)
        d.check('web_mapping_start', r.get('status') == 'SUCCEEDED' and bool(f.wait(lambda: gmap() == 'RUNNING', 10)), (st, r, gmap()))
        d.check('mapping_moves_positive_control', d.until(lambda: d.travelled(t0) > 0.5, 90), round(d.travelled(t0), 3))
        s3_renew(d, f, 'pause')                              # 일시정지는 정지 방향이라 갱신 실패여도 그대로 보낸다
        st, r = f.op('mapping_pause', lease)
        paused = bool(f.wait(lambda: gmap() == 'PAUSED', 20))
        d.check('web_mapping_pause_confirmed', paused, (st, r, gmap()))
        s3_still(d, 'no_motion_while_paused', time.time())
        if not s3_ready(d, f, lease, 'resume'):
            return
        t0 = time.time()
        st, r = f.op('mapping_resume', lease)
        d.check('web_mapping_resume', r.get('status') == 'SUCCEEDED', (st, r))
        d.check('moves_again_after_resume', d.until(lambda: d.travelled(t0) > 0.15, 40), round(d.travelled(t0), 3))
        st, r = f.op('mapping_stop', lease)
        stopped = bool(f.wait(lambda: gmap() == 'STOPPED', 20))
        d.check('web_mapping_stop_confirmed', stopped, (st, r, gmap()))
        s3_still(d, 'no_motion_after_stop', time.time())
        if not s3_ready(d, f, lease, 'save', arm=False):
            return
        st, r = s3_save(f, lease, 's3_map', 'floor-s3')
        text = json.dumps(r, ensure_ascii=False)
        mvid = next((w for w in re.findall(r'registered ([A-Za-z0-9._:@#-]+)', text)), None)
        from urllib.parse import quote
        # 지도 ID는 'label#hash' 꼴이다. '#'를 그대로 두면 URL 조각으로 잘려 조회가 실패한다(s3c). 서버는 경로를 unquote한다.
        version = f.api('GET', '/map-registry/maps/%s' % quote(mvid, safe=''), 'admin')[1] if mvid else {}
        version = version.get('map') or {}                  # 서버 응답 형식 {'map': {...}} (map_registry 3089-3093)
        d.check('web_save_registered_unverified', r.get('status') == 'SUCCEEDED' and version.get('verification_status') == 'UNVERIFIED',
                {'op': r, 'map_version_id': mvid, 'verification_status': version.get('verification_status')})
        # 실시간 지도 목표 1건과 취소
        if not s3_ready(d, f, lease, 'goal'):
            return
        mid, tried = s3_goal(d, f, lease, 's3-cancel')
        d.check('live_map_goal_moving', bool(mid), tried)
        if mid:
            tc = time.time()
            st, c = f.api('POST', '/missions/%s/cancel' % mid, 'admin', {})
            fin = f.terminal(mid, 20)
            d.spin(3.0)
            last = max((t for t, _, _ in d.nonzero(since=tc)), default=tc)
            d.check('web_cancel_confirmed_and_stops', fin.get('status') == 'CANCELED' and last - tc <= S3_CANCEL_STOP_S,
                    {'request': c.get('status'), 'final': fin.get('status'), 'last_nonzero_after_cancel_s': round(last - tc, 3)})
        # Central–Edge 링크 끊김 모사(central_net SIGSTOP)
        if not s3_ready(d, f, lease, 'link'):
            return
        mid, tried = s3_goal(d, f, lease, 's3-link')
        d.check('link_test_goal_moving', bool(mid), tried)
        if mid:
            cut = s3_ctl(d, 'link.stop')
            d.check('central_net_sigstop_applied', cut is not None, cut)
            if cut is not None:
                d.spin(6.0)
                last = max((t for t, _, _ in d.nonzero(since=cut)), default=cut)
                d.check('link_cut_stops_output', last - cut <= S3_LINK_STOP_S and d.travelled(cut + 1.0) < 0.05,
                        {'sigstop_wall': cut, 'last_nonzero_after_s': round(last - cut, 3), 'gt_travel_after_1s_m': round(d.travelled(cut + 1.0), 4)})
                resume_at = s3_ctl(d, 'link.cont')
                d.check('central_net_sigcont_applied', resume_at is not None, resume_at)
                if resume_at is not None:
                    d.spin(10.0)
                    d.check('no_auto_restart_after_link_restore', not d.nonzero(since=resume_at + 0.2) and d.travelled(resume_at) < 0.02,
                            {'nonzero': len(d.nonzero(since=resume_at + 0.2)), 'gt_travel_m': round(d.travelled(resume_at), 4),
                             'mission': f.status(mid).get('status')})
        t0 = time.time()
        f.op('disarm', lease)
        s3_still(d, 'no_motion_after_disarm', t0 + 0.5)
    finally:
        f.close()


# [Claude-05 2026-11-30] D5_RECORD=1(기본 끔): 맵핑 시나리오 동안 Central의 /tf(map→odom)·게이트 상태를 구독만 해 기록한다.
def start_central_record():
    if SCEN not in ('map', 'webmap') or os.environ.get('D5_RECORD') != '1':
        return None
    import signal
    import subprocess
    log = open(os.path.join(OUT, 'bag_central.log'), 'w')
    proc = subprocess.Popen(['ros2', 'bag', 'record', '-o', os.path.join(OUT, 'bag_central'), '/clock', '/tf', '/tf_static',
                             '/d5/gate/status'], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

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
        elif SCEN == 'webmap':
            if d.ready(120):
                scen_webmap(d)
    except Exception as exc:
        import traceback
        traceback.print_exc()
        d.check('driver_completed', False, repr(exc))
    if recorder is not None:                       # 기록 상태는 점검 항목이 아니라 로그로만 남긴다(판정에 섞지 않음)
        print('central_record_alive_at_end', recorder.poll() is None, flush=True)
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
