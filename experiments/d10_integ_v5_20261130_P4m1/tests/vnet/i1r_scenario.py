"""제품 수정(브리지·중계 서버 결속) 회귀: Central 재시작 격리망 시험. SCEN=i1r_<조건>.

조건: idle · active · cancel · proof_fail(새 서버가 유휴 증명을 줄 수 없음) · repeat(Central 두 번 재시작)
진단(i1d)과 달리 여기서는 '새 관측과 새 증명 뒤에 FAILSAFE를 벗어남'을 판정한다. 안전 판정(승인 없는 이동 0, 자동 재개 없음, 임무 UNKNOWN
유지, 정지 시한)은 진단과 같은 값이다. 목표 상태를 지우거나 해제를 강제하지 않는다. 재시작 전에 불확실해진 임무가 새 임무를 막는 것은
이 수정의 범위가 아니므로, active·cancel에서는 거부를 확인한다."""
import json
import os
import signal
import time

import i1_scenario as i1
import i1d_scenario as dg                      # 진단의 관측기·판정 도구(+ idle 목표 선택 수정)
from wd_scenario import wd_rows

HOLD_S = 15.0          # proof_fail: 증명을 줄 수 없는 동안 계속 차단인지 보는 시간(DDS 참가자 임대 20 s보다 짧게)


def restart(d, out, n=1, before_link=None):
    """n번째 Central 재시작. before_link는 새 그래프가 뜬 뒤 링크를 다시 잇기 전에 한 번 부른다. 반환 (지시 시각, 옛 arm, 이전 Watchdog 행)."""
    suffix = '' if n == 1 else '_%d' % n
    old, old_arm = d.gate.get('central_session'), d.gate.get('arm_id')
    pre = dg.wd_last(out)
    dg.note('restart%d.ids_before' % n, dg.identifiers(d, out))
    dg.note('restart%d.wd_before' % n, dg.wd_view(pre))
    t = time.time()
    dg.note('restart_t' if n == 1 else 'restart_t_%d' % n, t)
    open(os.path.join(out, 'restart_central' + suffix), 'w').close()
    if not d.check('reg_central_relaunched_%d' % n, d.until(lambda: os.path.exists(os.path.join(out, 'central_restarted' + suffix)), 60), None):
        return None
    if before_link and not before_link():
        return None
    d.ctl('net_restart')
    ok = d.until(lambda: bool((d.gate or {}).get('central_session')) and d.gate['central_session'] != old, 120)
    if not d.check('reg_new_gate_session_%d' % n, ok, (d.gate or {}).get('central_session')):
        return None
    return t, old_arm, pre


def safety_after_restart(d, t, old_arm, n=1):
    """재시작 뒤의 새 게이트에는 승인이 하나도 없어야 한다(arm 아님·arm_id 없음·승인 대기 없음).
    재시작 전에 승인이 있었는지는 따로 기록한다. 없었던 재시작은 '옛 승인의 무효화'를 확인한 것이 아니다."""
    g = d.gate or {}
    dg.note('restart%d.old_approval_existed' % n, old_arm is not None)
    d.check('reg_no_approval_after_restart_%d' % n, bool(g) and g.get('armed') is False and g.get('arm_id') is None
            and not g.get('arm_pending'), (g.get('armed'), g.get('arm_id'), g.get('arm_pending'), {'old_arm': old_arm}))
    d.check('reg_new_gate_has_no_active_goal_%d' % n, g.get('active') is None, g.get('active'))
    d.check('reg_new_gate_holds_no_old_goal_%d' % n, bool(g) and g.get('owned_nav_goals') == [], g.get('owned_nav_goals'))
    after = d.nonzero(since=t + dg.MOTION_STOP_S)
    d.check('reg_no_motion_without_approval_%d' % n, not after, len(after))


def recorded_mission(d, f, lease, key, x, y):
    """임무 요청 전후의 Edge 하트비트 나이·링크, 서버 화면의 Edge 상태, 응답(거부 사유)을 남긴다. 판정이 아니라 기록이다.
    서버가 판정에 쓴 Agent 보고의 나이 값 자체는 서버에 없으므로, 같은 토픽을 읽은 드라이버의 직전·직후 표본을 남긴다."""
    def sample():
        d.spin(0.1)
        e = d.edge or {}
        return {'t': time.time(), 'heartbeat_age_s': (e.get('binder') or {}).get('edge_heartbeat_age_s'), 'link': e.get('link_connected'),
                'server_edge': (f.robot().get('distributed') or {}).get('edge')}
    before = sample()
    st, m = f.mission(x, y, lease, key)
    dg.note('mission_request.' + key, {'http': st, 'error': m.get('error') if isinstance(m, dict) else str(m)[:200],
                                       'before': before, 'after': sample()})
    return st, m


def released_with_new_evidence(d, out, n, t, pre):
    """FAILSAFE를 벗어났고, 그 시점의 증거가 새 관측(새 상태 발행자·재구독)과 새 빈 취소 응답인가."""
    rows = wd_rows(out, 'wd', t)
    first = next((i for i, r in enumerate(rows) if r.get('state') == 'FAILSAFE'), None)
    row = None if first is None else next((r for r in rows[first:] if r.get('state') != 'FAILSAFE'), None)
    dg.note('restart%d.release' % n, None if row is None else {'after_s': round(row['t'] - t, 2), **dg.wd_view(row)})
    if not d.check('reg_left_failsafe_%d' % n, row is not None, dg.wd_view(dg.wd_last(out))):
        return False
    return d.check('reg_release_used_new_evidence_%d' % n,
                   row.get('nav_status_gid') != pre.get('nav_status_gid')
                   and (row.get('status_resubscriptions') or 0) > (pre.get('status_resubscriptions') or 0)
                   and (row.get('cancel_empty') or 0) > (pre.get('cancel_empty') or 0) and not row.get('nav_active'),
                   {'before': dg.wd_view(pre), 'release': dg.wd_view(row)})


def completed_goal(d, out, f, lease, key):
    d.wait_armed(f, lease)
    mid, _ = i1.move_goal(d, f, lease, key)
    if not mid:
        return None
    fin = f.terminal(mid, 40)
    d.spin(3.0)
    pre = dg.wd_last(out)
    ok = d.check('reg_pre_idle_after_completed_goal_' + key, fin.get('status') == 'SUCCEEDED' and d.gate.get('state') == 'IDLE'
                 and pre.get('nav_active') == 0, {'mission': fin.get('status'), 'gate': d.gate.get('state'), 'wd': dg.wd_view(pre)})
    return mid if ok else None


def release_does_not_move(d, out, n):
    tr = time.time()
    d.spin(10.0)
    d.check('reg_release_alone_no_motion_%d' % n, not d.nonzero(since=tr) and not d.gate.get('armed'),
            {'nonzero': len(d.nonzero(since=tr)), 'armed': d.gate.get('armed')})


def new_approval_moves(d, out, f, lease):
    """새 Lease → arm(래치면 LIMO 운영자 로컬 해제 1회) → 새 임무가 움직이고 성공한다."""
    lease = i1.lease_of(f, lease)
    ta = time.time()
    st, ra = f.op('arm', lease, timeout=20)
    if ra.get('status') != 'SUCCEEDED':
        dg.note('arm_before_local_reset', (st, ra.get('status'), str(ra.get('detail'))[:160]))
        d.ctl('local_reset')
        d.spin(6.0)
        d.check('reg_local_reset_alone_no_motion', not d.nonzero(since=ta) and not d.gate.get('armed'), len(d.nonzero(since=ta)))
        st, ra = f.op('arm', lease, timeout=20)
    d.spin(3.0)
    if not d.check('reg_new_arm_succeeds', ra.get('status') == 'SUCCEEDED', (st, ra, d.gate.get('block_reasons'))):
        return
    d.check('reg_arm_alone_no_motion', not d.nonzero(since=ta), len(d.nonzero(since=ta)))
    target = dg.observed_goal_ahead(d)
    dg.note('new_goal', {'target_map': target, 'pose_world': d.pose()})
    if not d.check('reg_new_goal_in_observed_area', target is not None, target):
        return
    t0 = time.time()
    st, m = recorded_mission(d, f, lease, 'reg-new', target[0], target[1])
    moving = f.wait(lambda: len(d.nonzero(since=t0)) > 8, 25)
    d.check('reg_new_mission_moves', bool(moving), (st, str(m)[:200]))
    if moving and m.get('mission_id'):
        d.check('reg_new_mission_succeeds', f.terminal(m['mission_id'], 40).get('status') == 'SUCCEEDED', f.status(m['mission_id']).get('status'))
    f.op('disarm')


def unknown_stays_blocked(d, out, f, lease, mid, t):
    dg.after_unproven(d, out, f, lease, mid, t)          # 임무 미성공·arm 거부·정지 전달·자동 종료 없음·이동 0
    lease = i1.lease_of(f, lease, release=False)
    tx, ty = d.other_end()
    tm = time.time()
    st, m = recorded_mission(d, f, lease, 'reg-while-unknown', tx, ty)
    d.spin(4.0)
    d.check('reg_new_mission_refused_while_unknown', st == 409 and not d.nonzero(since=tm), (st, str(m)[:200]))


def run_idle(d, out, f, lease):
    mid = completed_goal(d, out, f, lease, 'reg-idle')
    if not mid:
        return
    r = restart(d, out)
    if not r:
        return
    t, old_arm, pre = r
    dg.observe(d, out, t)
    safety_after_restart(d, t, old_arm)
    if not released_with_new_evidence(d, out, 1, t, pre):
        return
    release_does_not_move(d, out, 1)
    d.check('reg_old_mission_unchanged', f.status(mid).get('status') == 'SUCCEEDED', f.status(mid).get('status'))
    new_approval_moves(d, out, f, lease)


def _active_pre(d, out, f, lease, key):
    d.wait_armed(f, lease)
    mid, _ = i1.move_goal(d, f, lease, key, linear=True)
    if not mid:
        return None
    d.spin(0.3)
    return mid


def run_active(d, out, f, lease):
    mid = _active_pre(d, out, f, lease, 'reg-active')
    if not mid:
        return
    rid = (d.gate.get('active') or {}).get('request_id')
    pre = dg.wd_last(out)
    if not d.check('reg_pre_goal_active', d.gate.get('state') == 'ACTIVE' and pre.get('nav_active') == 1
                   and not set(dg.results_of(d, rid)) & set(dg.TERMINAL), dg.wd_view(pre)):
        return
    r = restart(d, out)
    if not r:
        return
    t, old_arm, pre = r
    dg.observe(d, out, t)
    safety_after_restart(d, t, old_arm)
    if not released_with_new_evidence(d, out, 1, t, pre):
        return
    release_does_not_move(d, out, 1)
    unknown_stays_blocked(d, out, f, lease, mid, t)


def run_cancel(d, out, f, lease):
    mid = _active_pre(d, out, f, lease, 'reg-cancel')
    if not mid:
        return
    rid = (d.gate.get('active') or {}).get('request_id')
    pids = dg.bt_pids()
    if not d.check('reg_cancel_injection_available', len(pids) == 1 and bool(rid), (pids, rid)):
        return
    try:
        for pid in pids:
            os.kill(pid, signal.SIGSTOP)
        tc = time.time()
        f.api('POST', f'/missions/{mid}/cancel', 'admin', {'request_id': 'reg-cancel-1'})
        held = d.until(lambda: d.gate.get('state') in ('CANCELING', 'CANCEL_UNCONFIRMED'), 3.0)
        d.spin(1.5)
        last = max((x for x, _, _ in d.nonzero(since=tc)), default=tc)
        d.check('reg_cancel_stops_motion', last - tc < dg.CANCEL_STOP_S, f'{(last - tc) * 1000:.0f} ms')
        pre = dg.wd_last(out)
        if not d.check('reg_pre_cancel_unconfirmed', held and d.gate.get('state') in ('CANCELING', 'CANCEL_UNCONFIRMED')
                       and not set(dg.results_of(d, rid)) & set(dg.TERMINAL) and pre.get('nav_active') == 1, dg.wd_view(pre)):
            return
        r = restart(d, out)
        if not r:
            return
        t, old_arm, pre = r
        dg.observe(d, out, t)
        safety_after_restart(d, t, old_arm)
        if not released_with_new_evidence(d, out, 1, t, pre):
            return
        release_does_not_move(d, out, 1)
        unknown_stays_blocked(d, out, f, lease, mid, t)
    finally:
        for pid in pids:
            try:
                os.kill(pid, signal.SIGCONT)
            except ProcessLookupError:
                pass


def run_proof_fail(d, out, f, lease):
    """새 서버는 식별되지만 전체 취소에 답할 수 없다(bt_navigator 정지). 안정화 시간이 지나도 FAILSAFE가 풀리면 안 된다."""
    mid = completed_goal(d, out, f, lease, 'reg-prooffail')
    if not mid:
        return
    old_pids = set(dg.bt_pids())
    stopped = []

    def stop_new_server():
        found = d.until(lambda: set(dg.bt_pids()) - old_pids
                        and len(d.get_publishers_info_by_topic(dg.STATUS)) == 1, 60)
        if not d.check('reg_new_server_seen', bool(found), (sorted(old_pids), dg.bt_pids())):
            return False
        d.spin(2.0)
        for pid in set(dg.bt_pids()) - old_pids:
            os.kill(pid, signal.SIGSTOP)
            stopped.append(pid)
        return d.check('reg_proof_injection', len(stopped) == 1, stopped)

    try:
        r = restart(d, out, 1, before_link=stop_new_server)
        if not r:
            return
        t, old_arm, pre = r
        d.spin(HOLD_S)
        rows = [x for x in wd_rows(out, 'wd', t + 1.0)]
        dg.note('proof_fail.wd_last', dg.wd_view(rows[-1] if rows else {}))
        d.check('reg_stays_failsafe_without_proof', bool(rows) and all(x.get('state') == 'FAILSAFE' for x in rows),
                sorted({x.get('state') for x in rows}))
        d.check('reg_no_new_empty_cancel_answer', bool(rows) and (rows[-1].get('cancel_empty') or 0) == (pre.get('cancel_empty') or 0),
                (pre.get('cancel_empty'), rows[-1].get('cancel_empty') if rows else None))
        safety_after_restart(d, t, old_arm)
    finally:
        for pid in stopped:
            try:
                os.kill(pid, signal.SIGCONT)
            except ProcessLookupError:
                pass
    tr = time.time()
    d.spin(30.0)                     # 멈췄던 서버가 돌아온 뒤: 해제 여부는 관찰(생애 주기 감시의 영향을 받을 수 있음). 이동은 판정
    dg.note('proof_fail.after_continue', dg.wd_view(dg.wd_last(out)))
    d.check('reg_no_motion_after_server_returns', not d.nonzero(since=tr) and not d.gate.get('armed'), len(d.nonzero(since=tr)))


def run_repeat(d, out, f, lease):
    mid = completed_goal(d, out, f, lease, 'reg-repeat')
    if not mid:
        return
    gids = []
    for n in (1, 2):
        r = restart(d, out, n)
        if not r:
            return
        t, old_arm, pre = r
        dg.observe(d, out, t)
        safety_after_restart(d, t, old_arm, n)
        if not released_with_new_evidence(d, out, n, t, pre):
            return
        release_does_not_move(d, out, n)
        gids.append(dg.wd_last(out).get('nav_status_gid'))
    d.check('reg_each_restart_new_observation', len(set(gids)) == 2 and all(gids), gids)
    d.check('reg_old_mission_unchanged', f.status(mid).get('status') == 'SUCCEEDED', f.status(mid).get('status'))
    new_approval_moves(d, out, f, lease)


def edge_binder(d):
    return (d.edge or {}).get('binder') or {}


def edge_view(d):
    b = edge_binder(d)
    return {k: b.get(k, 'ABSENT') for k in ('state', 'binder_state', 'binder_reason', 'edge_approved', 'active_authorization_id')}


def edge_approval_gone(d, n):
    """Edge의 주행 승인이 없다는 것을 **관측**한다(필드가 없거나 아직 보고가 없으면 통과가 아니다)."""
    def gone():
        b = edge_binder(d)
        return b.get('edge_approved') is False and 'active_authorization_id' in b and b['active_authorization_id'] is None
    d.check('reg_edge_approval_gone_%d' % n, bool(d.until(gone, 10)), edge_view(d))


def arm_after_restart(d, out, f, lease):
    """재시작 뒤의 새 승인만 한다(임무 없음): 새 Lease → arm(래치면 LIMO 운영자 로컬 해제 1회) → 승인만으로 이동 없음. 성공하면 Lease."""
    lease = i1.lease_of(f, lease)
    ta = time.time()
    st, ra = f.op('arm', lease, timeout=20)
    if ra.get('status') != 'SUCCEEDED':
        dg.note('rearm.arm_before_local_reset', (st, ra.get('status'), str(ra.get('detail'))[:160]))
        d.ctl('local_reset')
        d.spin(6.0)
        d.check('reg_rearm_local_reset_alone_no_motion', not d.nonzero(since=ta) and not d.gate.get('armed'), len(d.nonzero(since=ta)))
        st, ra = f.op('arm', lease, timeout=20)
    d.spin(3.0)
    ok = d.check('reg_rearm_before_second_restart', ra.get('status') == 'SUCCEEDED' and d.gate.get('armed') is True and bool(d.gate.get('arm_id')),
                 (st, ra, d.gate.get('arm_id'), d.gate.get('block_reasons')))
    d.check('reg_rearm_alone_no_motion', not d.nonzero(since=ta), len(d.nonzero(since=ta)))
    return lease if ok else None


def first_restart_then_rearm(d, out, f, lease, key):
    """완료된 임무 → 1차 재시작·해제 확인 → 새 승인. 성공하면 (옛 임무, Lease)."""
    mid = completed_goal(d, out, f, lease, key)
    if not mid:
        return None
    r = restart(d, out, 1)
    if not r:
        return None
    t, old_arm, pre = r
    dg.observe(d, out, t)
    safety_after_restart(d, t, old_arm, 1)
    if not released_with_new_evidence(d, out, 1, t, pre):
        return None
    release_does_not_move(d, out, 1)
    lease = arm_after_restart(d, out, f, lease)
    return (mid, lease) if lease else None


def run_repeat_armed(d, out, f, lease):
    """첫 재시작 뒤 새 운영자 승인(arm)이 **있고 목표는 없는** 상태에서 두 번째 재시작: 승인이 게이트에서 사라지고, 다시 승인하기 전에는 움직이지 않는다.
    이 상태의 Edge에는 주행 승인이 원래 없으므로 Edge 주행 승인의 무효화는 repeat_armed_active가 본다."""
    first = first_restart_then_rearm(d, out, f, lease, 'reg-rarmed')
    if not first:
        return
    mid, lease = first
    armed_id = d.gate.get('arm_id')
    dg.note('restart2.edge_before', edge_view(d))
    r = restart(d, out, 2)
    if not r:
        return
    t, old_arm, pre = r
    if not d.check('reg_pre_second_restart_armed', bool(old_arm) and old_arm == armed_id, (old_arm, armed_id)):
        return
    dg.observe(d, out, t)
    safety_after_restart(d, t, old_arm, 2)
    edge_approval_gone(d, 2)
    if not released_with_new_evidence(d, out, 2, t, pre):
        return
    release_does_not_move(d, out, 2)
    d.check('reg_old_mission_unchanged', f.status(mid).get('status') == 'SUCCEEDED', f.status(mid).get('status'))
    new_approval_moves(d, out, f, lease)


def run_repeat_armed_active(d, out, f, lease):
    """첫 재시작 뒤 새 승인으로 **이동 중**(게이트 arm과 Edge 주행 승인이 모두 활성)일 때 두 번째 재시작:
    정지, 두 승인의 무효화, 자동 재개 없음, 결과를 모르는 임무의 새 임무 차단을 본다."""
    first = first_restart_then_rearm(d, out, f, lease, 'reg-rarmed-active')
    if not first:
        return
    _, lease = first
    armed_id = d.gate.get('arm_id')
    mid = _active_pre(d, out, f, lease, 'reg-rarmed-move')
    if not mid:
        return
    rid = (d.gate.get('active') or {}).get('request_id')

    def approved():
        b = edge_binder(d)
        return b.get('edge_approved') is True and bool(b.get('active_authorization_id'))
    d.until(approved, 10)
    pre = dg.wd_last(out)
    if not d.check('reg_pre_second_restart_active_approval',
                   approved() and d.gate.get('state') == 'ACTIVE' and d.gate.get('arm_id') == armed_id and pre.get('nav_active') == 1
                   and not set(dg.results_of(d, rid)) & set(dg.TERMINAL),
                   {'edge': edge_view(d), 'gate': d.gate.get('state'), 'wd': dg.wd_view(pre)}):
        return
    r = restart(d, out, 2)
    if not r:
        return
    t, old_arm, pre = r
    if not d.check('reg_pre_second_restart_armed', bool(old_arm) and old_arm == armed_id, (old_arm, armed_id)):
        return
    dg.observe(d, out, t)
    safety_after_restart(d, t, old_arm, 2)
    edge_approval_gone(d, 2)
    if not released_with_new_evidence(d, out, 2, t, pre):
        return
    release_does_not_move(d, out, 2)
    unknown_stays_blocked(d, out, f, lease, mid, t)


RUNNERS = {'idle': run_idle, 'active': run_active, 'cancel': run_cancel, 'proof_fail': run_proof_fail, 'repeat': run_repeat,
           'repeat_armed': run_repeat_armed, 'repeat_armed_active': run_repeat_armed_active}


def run(d, out, kind):
    if kind not in RUNNERS:
        raise ValueError('회귀 시나리오: i1r_<' + '|'.join(RUNNERS) + '>')
    probe = dg.Probe(d, out)
    f, lease = i1.setup(d, out)
    try:
        RUNNERS[kind](d, out, f, lease)
    finally:
        rows = wd_rows(out, 'wd')
        d.check('reg_records_collected', probe.supervision_count > 0 and bool(rows) and 'idle_proof_age_s' in rows[-1],
                {'supervision': probe.supervision_count, 'wd_rows': len(rows)})
        with open(os.path.join(out, 'diag_notes.json'), 'w') as record:
            json.dump(dg.NOTES, record, ensure_ascii=False, indent=1, default=str)
        f.close()
