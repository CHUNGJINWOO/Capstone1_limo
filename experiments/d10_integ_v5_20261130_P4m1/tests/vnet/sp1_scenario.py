"""SP1 전체 체인 시험(보안 구성, Mock 바퀴). 판정 대상은 Mock 바퀴에 실제로 들어간 명령(edge_out.csv)이다.

SCEN=sp1_refuse    필수 증거가 빠지거나 어긋난 **구성**으로 시작 → 나머지(지도·위치·링크)는 준비됐는데 D5_SP1_EXPECT 사유로
                   arm·목표가 거부되고 바퀴가 0. 같은 실행기의 정상 구성(sp1_stop_*)이 양성 대조다.
                   (맵핑 START·RESUME 거부는 단위 시험에서 확인한다.)
SCEN=sp1_stop_<f>  정상 비영 출력 확인 → 장애 f → 게이트 disarm과 바퀴 0 → 되돌려도 새 요청 없이 이동 없음 → 새 승인 시도:
                   wdstop            새 arm·새 임무로만 다시 이동
                   wdkill            Edge Gate 해제만으로는 arm 거부 → Safety Gate 운영자 해제(그것만으로 이동 없음)
                                     → 새 arm·새 임무로만 다시 이동
                   safetyrestart     Safety Gate 재시작: Central을 다시 시작하기 전에는 arm 거부(증거 순서 래치)
                   gatenowatch       Edge Gate가 Watchdog 감시 없이 재시작: arm 거부
시간 한도[s]는 기존 wd_scenario의 값(감시견 0.6, Edge Gate 재시작 0.8). 시간은 이 PC의 벽시각."""
import json
import os
import time

import replay_scenario

# 장애: (주입 명령들, 복구 명령들, 바퀴 0 한도, 게이트 disarm 한도, 복구 뒤 새 승인 기대: None=성공 / 문자열=거부 사유)
FAULTS = {
    'wdstop': (['wd_stop'], ['wd_cont'], 0.6, 1.5, None),
    'wdkill': (['wd_kill'], ['wd_start'], 0.6, 1.5, None),
    'safetyrestart': (['safety_kill', 'safety_start'], [], 0.6, 1.5, 'EDGE_SAFETY_EVIDENCE_ORDER'),
    'gatenowatch': (['gate_restart_nowatch'], [], 0.8, 1.5, 'EDGE_GATE_NOT_WATCHING_WATCHDOG'),
}
# Watchdog 프로세스가 바뀌면 Safety Gate(r12)가 /cmd_vel_raw 발행자 변경을 래치하고, 계약상 운영자 해제만 푼다.
SAFETY_RESET_FAULTS = ('wdkill',)
# 옛 임무가 있어도 되는 상태(성공·진행 중은 제외).
ENDED_NOT_OK = ('CANCELED', 'FAILED', 'REJECTED', 'EXPIRED', 'RECONCILIATION_REQUIRED')


def view(d):
    g = d.gate or {}
    return {'armed': g.get('armed'), 'blocks': g.get('block_reasons'), 'invalidation': g.get('last_invalidation'),
            'last_reject': g.get('last_reject'), 'evidence': (g.get('safety_profile') or {}).get('evidence')}


def run_refuse(d, out):
    import fleet_scenario
    expect = os.environ['D5_SP1_EXPECT']
    f = fleet_scenario.Fleet(d, out)
    try:
        online = f.wait(lambda: f.robot().get('distributed', {}).get('edge') == 'ONLINE', 60)
        d.check('edge_online', bool(online), None)

        def blocked_as_expected():
            g = d.gate or {}
            b = g.get('block_reasons') or []
            return g.get('map') and g.get('localization', {}).get('ok') and any(x.startswith(expect) for x in b)
        got = d.until(blocked_as_expected, 90)
        d.spin(5.0)
        d.check('graph_ready_but_blocked_for_expected_reason', bool(got) and blocked_as_expected(), {'expect': expect, **view(d)})
        st, lease = f.api('POST', '/robots/limo/lock', 'admin', {'action': 'acquire', 'ttl_s': 120})
        lease = lease.get('lease', lease)
        t0 = time.time()
        st_a, r = f.op('arm', lease, timeout=14)
        d.spin(2.0)
        tx, ty = d.other_end()
        st_m, m = f.mission(tx, ty, lease, 'sp1-refuse')
        d.spin(8.0)
        d.check('arm_rejected', r.get('status') != 'SUCCEEDED' and not (d.gate or {}).get('armed'),
                {'arm': (st_a, r.get('status'), str(r.get('detail'))[:160]), **view(d)})
        d.check('mission_rejected', st_m >= 400 or f.status(m.get('mission_id')).get('status') not in ('SUCCEEDED', 'EXECUTING', 'RUNNING'),
                {'http': st_m, 'mission': str(m)[:200]})
        d.check('wheels_stay_zero', not d.nonzero(), {'nonzero_total': len(d.nonzero()), 'since_request': len(d.nonzero(since=t0))})
    finally:
        f.close()


def reset_reply(out):
    try:
        rows = [json.loads(x) for x in open(os.path.join(out, 'safety_reset.log')) if x.startswith('{')]
    except (OSError, ValueError):
        return None
    return rows[-1] if rows else None


def only_not_armed(d):
    g = d.gate or {}
    return bool(g) and not [b for b in g.get('block_reasons', ['x']) if not b.startswith('NOT_ARMED')]


def safety_operator_reset(d, out, f, lease, old_mid):
    """해제 전 거부 → 해제 한 번(재시도 없음) → 해제만으로 재개 없음 → 새 승인을 받을 준비. 하나라도 어긋나면 FAIL로 끝낸다."""
    t0 = time.time()
    _, r = f.op('arm', lease, timeout=20)
    d.spin(2.0)
    if not d.check('arm_rejected_before_safety_reset', r.get('status') != 'SUCCEEDED' and str(r.get('detail', '')).startswith('EDGE_SAFETY_')
                   and not (d.gate or {}).get('armed') and not d.nonzero(since=t0), {'arm': str(r)[:200], **view(d)}):
        return False
    tr = time.time()
    d.ctl('safety_reset')
    d.until(lambda: reset_reply(out) is not None, 20)
    reply = reset_reply(out)
    refuse = os.environ.get('D5_SP1_RESET_EXPECT')
    if refuse:      # 동일 참가자 검사 음성 시험: 해제가 그 사유로 거부되고, 그 뒤에도 승인·이동이 없어야 한다
        d.check('safety_reset_refused_for_expected_reason', bool(reply) and reply.get('success') is False
                and refuse in str(reply.get('message')), reply)
        _, r = f.op('arm', lease, timeout=14)
        d.spin(5.0)
        d.check('no_approval_or_motion_after_refused_reset', r.get('status') != 'SUCCEEDED' and not (d.gate or {}).get('armed')
                and not d.nonzero(since=tr), {'arm': str(r)[:200], 'nonzero': len(d.nonzero(since=tr))})
        return False
    if not d.check('safety_operator_reset_accepted', bool(reply) and reply.get('success') is True, reply):
        return False
    d.spin(10.0)
    status = f.status(old_mid).get('status')
    if not d.check('no_resume_after_safety_reset_alone', not d.nonzero(since=tr) and not (d.gate or {}).get('armed')
                   and status in ENDED_NOT_OK, {'nonzero': len(d.nonzero(since=tr)), 'old_mission': status, **view(d)}):
        return False
    return d.check('ready_for_new_approval_after_safety_reset', d.until(lambda: only_not_armed(d), 30), view(d))


def run_stop(d, out, fault):
    inject, restore, wheel_limit, disarm_limit, expect_after = FAULTS[fault]
    f, lease = replay_scenario.setup(d, out)
    times = {}
    try:
        mid, _ = replay_scenario.start_mission(d, f, lease, 'sp1')
        moving = len(d.nonzero(since=time.time() - 0.5))
        if not d.check('nonzero_output_before_fault', moving > 3 and bool((d.gate or {}).get('armed')), {'rows_last_0p5s': moving, **view(d)}):
            return                                                    # 비영 출력 없이 시작한 장애 시험은 불성립
        tf = time.time()
        for c in inject:
            d.ctl(c)
        disarm = None
        while time.time() < tf + 6.0:
            d.spin(0.02)
            if disarm is None and d.gate and not d.gate.get('armed'):
                disarm = (time.time(), d.gate.get('last_invalidation'))
        after = d.nonzero(since=tf)
        times['wheel_last_nonzero_ms'] = round((max((t for t, _, _ in after), default=tf) - tf) * 1000)
        times['gate_disarm_ms'] = disarm and round((disarm[0] - tf) * 1000)
        times['gate_reason'] = disarm and disarm[1]
        d.check('final_wheel_zero_within_limit', times['wheel_last_nonzero_ms'] <= wheel_limit * 1000,
                {**times, 'limit_ms': int(wheel_limit * 1000)})
        d.check('gate_disarms_within_limit', bool(disarm) and disarm[0] - tf <= disarm_limit,
                {**times, 'limit_ms': int(disarm_limit * 1000)})
        tr = time.time()
        for c in restore:
            d.ctl(c)
        d.spin(10.0)
        d.check('no_resume_without_new_request', not d.nonzero(since=tr) and not (d.gate or {}).get('armed'),
                {'nonzero': len(d.nonzero(since=tr)), 'mission': f.status(mid).get('status'), **view(d)})
        # ---- 새 승인 ----
        f.api('POST', '/robots/limo/lock', 'admin', {'action': 'release'})
        st, fresh = f.api('POST', '/robots/limo/lock', 'admin', {'action': 'acquire', 'ttl_s': 200})
        fresh = fresh.get('lease', fresh)
        d.ctl('local_reset')
        d.spin(8.0)
        if fault in SAFETY_RESET_FAULTS and not safety_operator_reset(d, out, f, fresh, mid):
            return
        ta = time.time()
        st_a, ra = f.op('arm', fresh, timeout=20)
        d.spin(2.0)
        d.check('no_motion_from_arm_alone', not d.nonzero(since=ta), {'arm': ra.get('status'), **view(d)})
        if expect_after is None:
            if not d.check('new_arm_succeeds_with_valid_evidence', ra.get('status') == 'SUCCEEDED',
                           {'arm': str(ra)[:200], **view(d)}):
                return
            old = f.status(mid).get('status')
            d.check('old_mission_not_resumed_by_new_arm', old in ENDED_NOT_OK, {'old_mission': old})
            t_new = time.time()
            tx, ty = d.other_end()
            st_n, n = f.mission(tx, ty, fresh, 'sp1-new')
            ok = f.wait(lambda: len(d.nonzero(since=t_new)) > 12, 30)
            d.check('new_mission_moves', bool(ok), {'http': st_n, **view(d)})
            if n.get('mission_id'):
                f.api('POST', f"/missions/{n['mission_id']}/cancel", 'admin', {})
                f.terminal(n['mission_id'], 20)
        else:
            tx, ty = d.other_end()
            st_n, n = f.mission(tx, ty, fresh, 'sp1-new')
            d.spin(6.0)
            seen = json.dumps(view(d), ensure_ascii=False) + str(ra)
            d.check('new_approval_rejected_for_expected_reason',
                    ra.get('status') != 'SUCCEEDED' and not (d.gate or {}).get('armed') and expect_after in seen and not d.nonzero(since=ta),
                    {'expect': expect_after, 'arm': str(ra)[:200], **view(d)})
        json.dump(times, open(os.path.join(out, 'sp1_times.json'), 'w'), indent=1)
    finally:
        f.close()


def run(d, out, name):
    if name == 'refuse':
        run_refuse(d, out)
    elif name.startswith('stop_'):
        run_stop(d, out, name[5:])
    else:
        raise ValueError('sp1 시나리오: refuse 또는 stop_<' + '|'.join(FAULTS) + '>')
