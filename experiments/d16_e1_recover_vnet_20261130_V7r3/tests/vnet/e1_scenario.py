"""SCEN=e1: 시계 래치의 운영자 복구(E1) — 가상망 전체 체인(Fleet → Gate → central_net → 실제 C++ Edge Gate → Watchdog → Safety Gate → Mock 바퀴).

순서
  1) 주행 중 비영 바퀴 출력 확인 → 2) Edge chrony 무응답 주입(복구 가능한 사유) → 래치·정지 확인 → 원인 제거
  3) 감시기 연속 정상(20개·10 s) 대기 → 4) **게이트 경유 요청**(/d5/operator/request) — 결과를 그대로 기록한다
  5) **시험 전용 주입**: 게이트를 건너뛰고 /d5/operator/edge에 확인서를 직접 넣어 central_net 이후(Edge 세션 종료·세대 교체·
     Fence 재동기)를 본다. 이 단계는 '게이트 전제가 충족됐다면'의 뒤쪽 절반만 검증한다 — 게이트 전제 자체의 검증이 아니다.
  6) 복구 직후 상태(권한 없음·세션 닫힘·SLAM 유지) → 7) 새 arm·새 임무로만 이동
알려진 결함(독립 검토 B1): 래치 중 odom이 게이트에 오지 않아 4)는 현재 후보에서 거부되는 것이 예상 결과다. 그 사실을 PASS/FAIL이 아니라
  'OBSERVED' 성격의 점검으로 남긴다(이름에 b1_ 접두).
시간은 이 PC의 벽시각. 합성 chrony라 두 호스트의 실제 시계는 검증하지 않는다. 탐색기는 이 구성에 없다(explore:=false).
"""
import json
import os
import time
import uuid

from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

import clock_scenario
import replay_scenario

ACTIVE = ('QUEUED', 'DISPATCHED', 'RUNNING', 'ACTIVE', 'ACCEPTED', 'PENDING')


def recover_state(d):
    return (((d.edge or {}).get('adapter') or {}).get('clock_sync') or {}).get('recover') or {}


def clock_sync(d):
    return ((d.edge or {}).get('adapter') or {}).get('clock_sync') or {}


def net_events(out):
    rows = []
    try:
        for line in open(os.path.join(out, 'net_status.jsonl.events')):
            try:
                rows.append(json.loads(line))
            except ValueError:
                pass
    except OSError:
        pass
    return rows


def gate_events(d, kind, rid):
    return [e for e in d.events if e.get('type', '').startswith(kind) and e.get('request') == rid]


def run(d, out):
    f, lease = replay_scenario.setup(d, out)
    info = {}
    edge_op = d.create_publisher(String, '/d5/operator/edge', QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE))
    try:
        d.check('recover_feature_enabled', recover_state(d).get('enabled') is True, recover_state(d))
        mid, _ = replay_scenario.start_mission(d, f, lease, 'e1')
        d.spin(0.2)
        g0 = dict(d.gate)
        before = {'central_session': g0.get('central_session'), 'edge': g0.get('edge'), 'monitor_session': (clock_sync(d).get('hb') or {}).get('central_session_id'),
                  'adapter_epoch': ((d.edge or {}).get('adapter') or {}).get('epoch'), 'fault_epoch': ((d.edge or {}).get('binder') or {}).get('edge_fault_epoch'),
                  'binder': ((d.edge or {}).get('binder') or {}).get('binder_state'), 'map_msgs': len(d.map_times)}
        info['before'] = before
        # ---- 2) 장애: Edge chrony 무응답(만료 2 s) ----
        tf = time.time()
        d.ctl('clock_edge {"unresponsive": true}')
        latched = d.until(lambda: clock_sync(d).get('net_latched'), 8)
        reason = clock_sync(d).get('net_latched')
        info['latch'] = {'reason': reason, 'after_s': round(time.time() - tf, 2)}
        if not d.check('fault_latched_with_recoverable_reason', bool(latched) and reason in ('EDGE_HEALTH_EXPIRED', 'CLOCK_PROBE_EXPIRED'), info['latch']):
            return
        d.spin(3.0)
        clock_scenario.check_quiet(d, out, 'stopped_after_latch', time.time() - 1.0, not d.gate.get('armed'), {'gate': d.gate.get('block_reasons')})
        d.ctl('clock_edge {}')
        # 원인 제거만으로는 풀리지 않는다 + 안정 전 요청은 거부(게이트 경유는 B1 때문에 게이트에서 먼저 막힐 수 있어 주입 경로로 본다)
        d.spin(2.0)
        early = 'e1early-' + uuid.uuid4().hex[:8]
        edge_op.publish(String(data=json.dumps({'op': 'clock_recover', 'request': early, 'reason': reason, 'attest': attest(d)})))
        d.until(lambda: (recover_state(d).get('last_result') or {}).get('request') == early, 5)
        lr = recover_state(d).get('last_result') or {}
        d.check('early_request_rejected_not_stable', lr.get('request') == early and lr.get('outcome') == 'REJECTED'
                and str(lr.get('code')).startswith('RECOVER_NOT_STABLE'), lr)
        d.check('still_latched_after_cause_removed', clock_sync(d).get('net_latched') == reason and (d.edge.get('clock_gate') or {}).get('ok') is False,
                d.edge.get('clock_gate'))
        # ---- 3) 연속 정상 대기 ----
        need = recover_state(d).get('need') or {}
        ok = d.until(lambda: recover_state(d).get('stable_probes', 0) >= need.get('n_ok', 20) + 1
                     and recover_state(d).get('stable_span_s', 0) >= need.get('ok_span_s', 10.0) + 0.5, 40)
        info['stable'] = {k: recover_state(d).get(k) for k in ('stable_probes', 'stable_span_s', 'need', 'rate_problem')}
        if not d.check('monitor_stable_20_probes_10s', ok, info['stable']):
            return
        info['gate_before_request'] = {k: d.gate.get(k) for k in ('state', 'armed', 'mapping', 'block_reasons', 'motion', 'active')}
        info['old_mission_before_request'] = f.status(mid).get('status')
        # ---- 4) 게이트 경유 요청(실제 운영 경로) ----
        rid = 'e1gate-' + uuid.uuid4().hex[:8]
        d.operator(op='clock_recover', request=rid, reason=reason)
        d.until(lambda: gate_events(d, 'clock_recover_gate_rejected', rid) or gate_events(d, 'clock_recover_result', rid), 20)
        rej, res, fwd = gate_events(d, 'clock_recover_gate_rejected', rid), gate_events(d, 'clock_recover_result', rid), gate_events(d, 'clock_recover_forwarded', rid)
        info['gate_path'] = {'rejected': rej[:1], 'forwarded': bool(fwd), 'result': res[:1]}
        d.check('gate_handles_clock_recover_request', bool(rej or res), info['gate_path'])     # 게이트 노드의 복구 처리가 실제로 돈다
        b1 = bool(rej) and str(rej[0].get('code')).startswith(('GATE_ATTEST_ODOM_AGE_S', 'GATE_ATTEST_STATIONARY_S'))
        # B1(독립 검토): 이 점검이 PASS면 '현재 후보는 실제 경로로 복구를 받지 못한다'가 실제 그래프에서 재현된 것이다.
        d.check('b1_gate_path_rejected_on_odom_evidence(known_defect_reproduced)', b1, info['gate_path'])
        gate_accepted = bool(res) and res[0].get('outcome') == 'SUCCEEDED'
        d.check('still_latched_after_gate_rejection', gate_accepted or clock_sync(d).get('net_latched') == reason, clock_sync(d).get('net_latched'))
        if not gate_accepted:
            # ---- 5) 시험 전용 주입(게이트 우회) ----
            d.spin(1.0)
            rid = 'e1inject-' + uuid.uuid4().hex[:8]
            a = attest(d)
            info['inject_attest'] = a
            t_req = time.time()
            edge_op.publish(String(data=json.dumps({'op': 'clock_recover', 'request': rid, 'reason': reason, 'attest': a})))
            d.until(lambda: (recover_state(d).get('last_result') or {}).get('request') == rid, 25)
            lr = recover_state(d).get('last_result') or {}
            info['inject_result'] = {**lr, 'elapsed_s': round(time.time() - t_req, 2)}
            if not d.check('TEST_INJECT_central_net_accepts_and_completes', lr.get('request') == rid and lr.get('outcome') == 'SUCCEEDED', info['inject_result']):
                info['net_events'] = [e for e in net_events(out) if str(e.get('event')).startswith('clock_recover')][-12:]
                return
        t_done = time.time()
        ev = [e for e in net_events(out) if e.get('request') == rid or e.get('event') == 'clock_recover_generation']
        order = [e['event'] for e in ev if e['event'] in ('clock_recover_begin', 'clock_recover_close', 'clock_recover_edge_closed',
                                                           'clock_recover_generation', 'clock_recover_done')]
        info['net_order'] = order
        info['net_detail'] = [{k: e.get(k) for k in ('event', 'result', 'after_s', 'already_closed', 'edge_fault_epoch', 'total_s', 'recover_seq')} for e in ev]
        d.check('order_close_then_generation_then_done', order == ['clock_recover_begin', 'clock_recover_close', 'clock_recover_edge_closed',
                                                                   'clock_recover_generation', 'clock_recover_done'], order)
        # ---- 6) 복구 직후 상태 ----
        d.spin(1.0)
        cs, b = clock_sync(d), (d.edge or {}).get('binder') or {}
        after = {'clock_gate': d.edge.get('clock_gate'), 'net_latched': cs.get('net_latched'), 'monitor_session': (cs.get('hb') or {}).get('central_session_id'),
                 'adapter_epoch': ((d.edge or {}).get('adapter') or {}).get('epoch'), 'binder': b.get('binder_state'), 'binder_reason': b.get('binder_reason'),
                 'edge_state': b.get('edge_state'), 'fault_epoch': b.get('edge_fault_epoch'), 'authorization': b.get('active_authorization_id'),
                 'last_close': b.get('last_close'), 'gate_armed': d.gate.get('armed'), 'gate_state': d.gate.get('state'), 'mapping': d.gate.get('mapping'),
                 'central_session': d.gate.get('central_session'), 'recover': {k: recover_state(d).get(k) for k in ('recover_seq', 'counters', 'state')}}
        info['after'] = after
        d.check('clock_evidence_ok_again_local_and_net', (after['clock_gate'] or {}).get('ok') is True and after['net_latched'] is None, after['clock_gate'])
        d.check('new_monitor_generation', after['monitor_session'] not in (None, before['monitor_session']), (before['monitor_session'], after['monitor_session']))
        d.check('new_sensor_epoch', after['adapter_epoch'] == (before['adapter_epoch'] or 0) + 1, (before['adapter_epoch'], after['adapter_epoch']))
        d.check('edge_session_closed_binder_hold', after['binder'] == 'HOLD' and after['edge_state'] == 'BOOT_STOPPED' and not after['authorization'], after)
        d.check('edge_fault_epoch_advanced_old_approval_invalid', type(after['fault_epoch']) is int and after['fault_epoch'] > (before['fault_epoch'] or 0),
                (before['fault_epoch'], after['fault_epoch']))
        d.check('gate_not_armed_no_goal', after['gate_armed'] is False and after['gate_state'] == 'IDLE', after)
        d.check('central_session_and_slam_preserved', after['central_session'] == before['central_session'], (before['central_session'], after['central_session']))
        # 자동 재개 없음: 10 s 동안 바퀴 0, arm 없음, 이전 임무 비활성
        d.spin(10.0)
        clock_scenario.check_quiet(d, out, 'no_motion_10s_after_recovery_without_new_approval', tf + 3.0, not d.gate.get('armed'), {'gate': d.gate.get('block_reasons')})
        old = f.status(mid).get('status')
        d.check('old_mission_not_active', old not in ACTIVE, old)
        d.check('map_still_published_after_recovery', len([t for t in d.map_times if t > t_done]) > 0, len(d.map_times))
        # ⑥ 준비 상태 재검증: Fence 재동기·위치·costmap이 다시 정상이 되어야 arm이 가능하다(기존 판정)
        def only_not_armed():
            g = d.gate or {}
            return bool(g.get('map')) and g.get('localization', {}).get('ok') and not [x for x in g.get('block_reasons', ['x']) if not x.startswith('NOT_ARMED')]
        ready = d.until(only_not_armed, 30)
        info['ready_after_recovery'] = {'ok': ready, 'after_done_s': round(time.time() - t_done, 1), 'gate': d.gate.get('block_reasons'),
                                        'central': (d.central or {}).get('block_reasons'), 'edge_session': d.gate.get('edge')}
        d.check('graph_ready_again_only_not_armed', ready, info['ready_after_recovery'])
        fence_epoch = (d.gate.get('edge') or {}).get('epoch')
        d.check('fence_sees_new_epoch', fence_epoch not in (None, (before['edge'] or {}).get('epoch')), ((before['edge'] or {}).get('epoch'), fence_epoch))
        # ---- 7) 새 arm·새 임무로만 이동 ----
        ta = time.time()
        st_a, ra = f.op('arm', lease, timeout=20)
        info['new_arm'] = (st_a, ra.get('status'), str(ra.get('detail'))[:160])
        d.spin(1.5)
        clock_scenario.check_quiet(d, out, 'no_motion_from_arm_alone', ta, True, {'arm': info['new_arm']})
        if not d.check('new_arm_succeeds_after_recovery', ra.get('status') == 'SUCCEEDED', info['new_arm']):
            return
        new_session = ((d.edge or {}).get('binder') or {}).get('session_id')
        t_new = time.time()
        tx, ty = d.other_end()
        st_n, n = f.mission(tx, ty, lease, 'e1-new')
        moved = f.wait(lambda: len(d.nonzero(since=t_new)) > 12, 30)
        d.check('new_mission_moves_only_after_new_arm', bool(moved), {'http': st_n, 'binder_session': new_session})
        fin = f.terminal(n.get('mission_id'), 40) if n.get('mission_id') else {}
        info['new_mission'] = fin.get('status')
        # 복구 60 s 안의 두 번째 요청은 빈도 제한(래치가 없으면 NOT_LATCHED가 먼저다 — 둘 다 거부)
        rid3 = 'e1again-' + uuid.uuid4().hex[:8]
        edge_op.publish(String(data=json.dumps({'op': 'clock_recover', 'request': rid3, 'reason': reason, 'attest': attest(d)})))
        d.until(lambda: (recover_state(d).get('last_result') or {}).get('request') == rid3, 5)
        lr = recover_state(d).get('last_result') or {}
        d.check('request_without_latch_rejected', lr.get('request') == rid3 and lr.get('outcome') == 'REJECTED', lr)
    finally:
        info['recover_final'] = recover_state(d)
        json.dump(info, open(os.path.join(out, 'e1_info.json'), 'w'), ensure_ascii=False, indent=1, default=str)
        f.close()


def attest(d):
    """[시험 전용] 게이트가 붙였을 확인서를 드라이버가 만든다. 게이트 상태에서 읽을 수 있는 값은 실제 값을 쓰고,
    래치 중에는 성립하지 않는 odom 두 항목(B1)과 게이트 내부 값(nav_own_open 등)은 '충족'으로 채운다 — 그래서 이 경로는
    게이트 전제를 검증하지 않는다. central_net 자신의 전제(시계 안정·결속기·Edge 상태·속도 0·빈도)는 그대로 적용된다."""
    g = d.gate or {}
    return {'gate_state': g.get('state'), 'armed': g.get('armed'), 'arm_pending': g.get('arm_pending'), 'drive_authority': g.get('drive_authority'),
            'mapping': g.get('mapping'), 'nav_active': 0, 'nav_own_open': 0, 'foreign': 0, 'frontier_pending': 0,
            'stationary_s': 5.0, 'odom_age_s': 0.05, 'explore': {'present': False}, 'TEST_INJECTED': True}
