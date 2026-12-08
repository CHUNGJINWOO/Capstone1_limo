"""I-1: 실제 Central 목표 게이트·Safety Gate(r12) 코드와 웹 관제(Fleet 서버·분산 Agent) 사이의 **인터페이스·상태 계약** 확인.

구성은 격리 가상망의 기존 D5 시험과 같다(모터·시리얼 없음, 바퀴·센서는 Mock). **최종 V1 안전 검증이 아니다.** 화면 렌더링은 보지 않고
서버의 화면용 값까지만 본다(화면 판정 논리는 tools/i1_ui_logic_check.cjs로 따로 확인). 정지 시간은 기록만 하며 실차 허용값이 아니다.
SCEN=i1_contract  상태 전달·정상 대기 not_ready·승인/Lease·ICP 미준비·맵핑·취소 계약
SCEN=i1_stall     STALL_PENDING(지속 허용·새 목표 차단)·STALL_LATCHED(정지·운영자 해제·새 승인)
SCEN=i1_agent     Agent 강제 종료 → 불확실 임무 → 게이트 종료 증거로만 복구 → 새 승인
SCEN=i1_restart   Central 재시작 → 이전 승인 무효·UNKNOWN 유지·새 이동 차단(local_side.sh의 재시작 사용)

장애 주입은 센서 모형 입력만 바꾼다($OUT/inject_* 파일에 '1'/'0'). Gate 임계값·매개변수·승인 조건은 바꾸지 않는다.
확인하지 못한 항목은 PASS로 적지 않는다. 관찰만 한 값은 $OUT/i1_notes.json에 남긴다.
"""
import json
import os
import signal
import time

import fleet_scenario
import replay_scenario
import sp1_scenario

ENDED_NOT_OK = ('CANCELED', 'FAILED', 'REJECTED', 'EXPIRED', 'RECONCILIATION_REQUIRED')
NOTES = {}


def note(key, value):
    NOTES[key] = value
    print('NOTE', key, str(value)[:300], flush=True)


def flag(out, name, on):
    """Mock 센서 모형이 읽는 주입 표시. 지우지 않고 '0'으로 끈다."""
    tmp = os.path.join(out, name + '.tmp')
    with open(tmp, 'w') as f:
        f.write('1' if on else '0')
    os.replace(tmp, os.path.join(out, name))


def web(f):
    return f.robot().get('distributed') or {}


def evidence(d):
    return ((d.gate or {}).get('safety_profile') or {}).get('evidence') or {}


def required_bad(gate):
    sp = (gate or {}).get('safety_profile') or {}
    return {n: sp.get('evidence', {}).get(n) for n in sp.get('required', []) if sp.get('evidence', {}).get(n) != 'OK'}


def diff(gate, view):
    """같은 시점이어야 하는 게이트 상태와 서버 화면 값의 차이 목록."""
    if not gate or not view:
        return ['표본 없음']
    out = []
    wg = view.get('goal_gate') or {}
    for key in ('armed', 'arm_id', 'mapping', 'state'):
        if wg.get(key) != gate.get(key):
            out.append(f'{key}: gate={gate.get(key)} web={wg.get(key)}')
    gp, wp = gate.get('safety_profile') or {}, view.get('safety_profile') or {}
    ge = {k: str(v)[:160] for k, v in (gp.get('evidence') or {}).items()}
    if ge != (wp.get('evidence') or {}) or gp.get('profile') != wp.get('profile'):
        out.append(f'safety_profile: gate={ge} web={wp.get("evidence")}')
    missing = [b[:160] for b in gate.get('block_reasons', []) if b[:160] not in (view.get('block_reasons') or [])]
    if missing:
        out.append(f'차단 사유 누락: {missing}')
    if bool(required_bad(gate)) != bool(view.get('new_goal_block')):
        out.append(f'new_goal_block={view.get("new_goal_block")} 필수 증거 미충족={required_bad(gate)}')
    if view.get('drive_authority') and not gate.get('drive_authority'):
        out.append('웹만 구동 허가 표시')
    return out


def consistent(d, f, out, label, timeout=3.0):
    """Agent 주기(0.5 s)를 감안해 timeout 안에 일치하는 표본이 있으면 일치. 모든 비교 표본은 i1_pairs.jsonl에 남긴다."""
    end, last = time.time() + timeout, ['표본 없음']
    while time.time() < end:
        d.spin(0.1)
        before = json.loads(json.dumps(d.gate)) if d.gate else None
        view = web(f)
        d.spin(0.05)
        found = diff(d.gate, view)
        if found:
            found = diff(before, view) and found
        with open(os.path.join(out, 'i1_pairs.jsonl'), 'a') as record:
            record.write(json.dumps({'t': time.time(), 'label': label, 'consistent': not found, 'gate': d.gate, 'web': view}, ensure_ascii=False) + '\n')
        if not found:
            return d.check('i1_web_matches_gate:' + label, True, '')
        last = found
    return d.check('i1_web_matches_gate:' + label, False, last)


def lease_of(f, old=None, release=True, ttl=300):
    """새 Lease를 받는다. 불확실 임무가 있으면 서버는 새 Lease를 주지 않으므로(release=False) 같은 소유자의 갱신만 시도하고,
    실패하면 이전 값을 그대로 돌려준다(그 값으로 하는 요청이 거부되는지는 부르는 쪽이 판정한다)."""
    if release:
        f.api('POST', '/robots/limo/lock', 'admin', {'action': 'release'})
    st, lease = f.api('POST', '/robots/limo/lock', 'admin', {'action': 'acquire', 'ttl_s': ttl})
    lease = lease.get('lease', lease)
    return lease if isinstance(lease, dict) and lease.get('epoch') else old


def code_of(reply):
    return ((reply or {}).get('error') or {}).get('code')


def new_events(d, start, kind):
    return [e for e in d.events[start:] if e.get('type') == kind]


def safety_not_ready_since(out, offset):
    """Edge가 보낸 Safety Gate 상태의 not_ready 값들(원자료 net_status.jsonl의 새 줄)."""
    values, path = [], os.path.join(out, 'net_status.jsonl')
    with open(path) as f:
        f.seek(offset)
        for line in f:
            try:
                s = json.loads(line).get('safety')
            except ValueError:
                continue
            if isinstance(s, dict):
                values.append((s.get('state'), tuple(s['not_ready']) if isinstance(s.get('not_ready'), list) else None))
    return values


def move_goal(d, f, lease, key, linear=False):
    """임무를 만들고 이동을 확인한다. linear=True면 제자리 회전이 아니라 전진 명령(0.07 m/s 이상)이 나올 때까지 기다린다."""
    tx, ty = d.other_end()
    t0 = time.time()
    st, m = f.mission(tx, ty, lease, key)
    if linear:
        moving = d.until(lambda: sum(v >= 0.07 for _, v, _ in d.nonzero(since=time.time() - 0.4)) >= 4, 30)
    else:
        moving = f.wait(lambda: len(d.nonzero(since=t0)) > 8, 25)
    d.check(key + '_moving', bool(moving), (st, str(m)[:200]))
    return (m.get('mission_id') if moving else None), t0


def setup(d, out):
    f, lease = replay_scenario.setup(d, out)
    online = f.wait(lambda: web(f).get('central') == 'ONLINE' and web(f).get('edge') == 'ONLINE', 40)
    d.check('i1_view_online', bool(online), web(f).get('block_reasons'))
    return f, lease


# ---------------------------------------------------------------- 계약
def run_contract(d, out, f, lease):
    g = d.gate or {}
    d.check('i1_gate_status_has_sp1_and_web_fields', 'safety_profile' in g and 'recent_results' in g, sorted(g))
    # 정상 대기 60 s: 필수 증거 OK, not_ready 빈 목록, 서버의 새 목표 차단 없음, 이동 없음
    offset = os.path.getsize(os.path.join(out, 'net_status.jsonl'))
    t0, bad, n = time.time(), [], 0
    while time.time() - t0 < 60:
        d.spin(1.0)
        v = web(f)
        n += 1
        if required_bad(d.gate) or v.get('new_goal_block') or not v.get('safety_profile'):
            bad.append((round(time.time() - t0, 1), required_bad(d.gate), v.get('new_goal_block')))
    seen = safety_not_ready_since(out, offset)
    d.check('i1_normal_wait_all_evidence_ok', n >= 40 and not bad, {'samples': n, 'bad': bad[:5], 'bad_count': len(bad)})
    odd = sorted({v for v in seen if v != ('NORMAL', ())}, key=str)
    d.check('i1_normal_wait_not_ready_empty', len(seen) > 100 and not odd, {'edge_samples': len(seen), 'other_values': odd[:5]})
    d.check('i1_no_motion_while_waiting', not d.nonzero(since=t0), len(d.nonzero(since=t0)))
    consistent(d, f, out, 'normal_not_armed')
    # 승인·Lease
    f.api('POST', '/robots/limo/lock', 'admin', {'action': 'release'})
    st, r = f.op('arm')
    d.check('i1_arm_without_lease_rejected', st == 409 and not d.gate.get('armed'), (st, r))
    lease = lease_of(f, release=False)
    ta = time.time()
    st, r = f.op('arm', lease)
    d.check('i1_arm_succeeds_with_lease', r.get('status') == 'SUCCEEDED' and d.gate.get('armed'), (st, r))
    consistent(d, f, out, 'armed')
    d.spin(2.0)
    d.check('i1_arm_alone_no_motion', not d.nonzero(since=ta), len(d.nonzero(since=ta)))
    # 정지 중 ICP 미준비: Gate는 NORMAL을 유지한 채 not_ready로 알린다(3B1) → 새 승인만 차단
    ti = time.time()
    flag(out, 'inject_icp_low', True)
    try:
        got = d.until(lambda: str(evidence(d).get('safety', '')).startswith('EDGE_SAFETY_NOT_READY'), 8)
        d.check('i1_icp_not_ready_reaches_gate', got, evidence(d))
        shown = f.wait(lambda: 'NOT_READY' in str(web(f).get('new_goal_block')), 5)
        d.check('i1_icp_not_ready_shown_on_web', bool(shown), web(f).get('new_goal_block'))
        consistent(d, f, out, 'icp_not_ready')
        tx, ty = d.other_end()
        st, m = f.mission(tx, ty, lease, 'i1-icp')
        d.check('i1_new_mission_refused_while_not_ready', st == 409 and code_of(m) in ('safety_evidence_not_ready', 'central_goal_gate_not_ready'), (st, m))
        note('icp_not_ready.armed_kept', d.gate.get('armed'))
        note('icp_not_ready.mission_error_code', code_of(m))
    finally:
        flag(out, 'inject_icp_low', False)
    cleared = f.wait(lambda: not required_bad(d.gate) and not web(f).get('new_goal_block'), 20)
    d.check('i1_not_ready_clears_after_recovery', bool(cleared), {'evidence': evidence(d), 'web': web(f).get('new_goal_block')})
    d.spin(3.0)
    d.check('i1_no_motion_during_icp_case', not d.nonzero(since=ti), len(d.nonzero(since=ti)))
    # 임무 + 이동 중 맵핑 거부(웹 병합 조각) + 게이트 종료 결과 전달
    if not d.gate.get('armed'):
        f.op('arm', lease)
    mid, _ = move_goal(d, f, lease, 'i1-ok')
    if mid:
        consistent(d, f, out, 'driving')
        n0 = len(d.events)
        d.operator(op='mapping', action='start')
        d.until(lambda: bool(new_events(d, n0, 'mapping_rejected')), 5)
        codes = [e.get('code') for e in new_events(d, n0, 'mapping_rejected')]
        d.check('i1_gate_refuses_mapping_during_goal', bool(codes) and 'NAVIGATION_GOAL_ACTIVE' in str(codes) and d.gate.get('mapping') == 'IDLE', codes)
        fin = f.terminal(mid, 60)
        d.check('i1_mission_succeeded', fin.get('status') == 'SUCCEEDED', (fin.get('status'), fin.get('detail')))
        rows = (d.gate or {}).get('recent_results') or []
        d.check('i1_recent_results_carry_terminal', any(x.get('outcome') == 'SUCCEEDED' for x in rows), rows[-3:])
    # 맵핑 계약
    d.wait_armed(f, lease)
    st, r = f.op('mapping_start', lease)
    d.check('i1_mapping_start', r.get('status') == 'SUCCEEDED' and d.gate.get('mapping') == 'RUNNING', (st, r))
    consistent(d, f, out, 'mapping_running')
    tx, ty = d.other_end()
    st, m = f.mission(tx, ty, lease, 'i1-during-map')
    d.check('i1_web_refuses_mission_while_mapping', st == 409 and code_of(m) == 'mapping_active', (st, m))
    rid = d.goal(tx, ty, source='operator')
    out_code = d.outcome(rid, ('REJECTED', 'VALIDATING', 'ACTIVE'), 8)
    d.check('i1_gate_refuses_goal_while_mapping', out_code[0] == 'REJECTED' and out_code[1].startswith('MAPPING_ACTIVE'), out_code)
    f.op('mapping_pause', lease, timeout=30)
    d.check('i1_mapping_paused', d.until(lambda: d.gate.get('mapping') == 'PAUSED', 15), d.gate.get('mapping'))
    consistent(d, f, out, 'mapping_paused')
    st, m = f.mission(tx, ty, lease, 'i1-during-pause')
    d.check('i1_web_refuses_mission_while_paused', st == 409, (st, m))
    f.op('mapping_stop', lease, timeout=30)
    d.check('i1_mapping_stopped', d.until(lambda: d.gate.get('mapping') == 'STOPPED', 15), d.gate.get('mapping'))
    # 취소 계약
    d.check('i1_ready_for_cancel_case', d.until(lambda: sp1_scenario.only_not_armed(d) or d.gate.get('armed'), 40), sp1_scenario.view(d))
    lease = lease_of(f, lease)
    d.wait_armed(f, lease)
    mid, _ = move_goal(d, f, lease, 'i1-cancel')
    if mid:
        tc = time.time()
        body = {'request_id': 'i1-cancel-request-1'}
        st1, c1 = f.api('POST', f'/missions/{mid}/cancel', 'admin', body)
        st2, c2 = f.api('POST', f'/missions/{mid}/cancel', 'admin', body)
        d.check('i1_cancel_accepted_not_final', st1 == 202 and c1.get('status') == 'CANCELING', (st1, c1.get('status'), st2))
        fin = f.terminal(mid, 20)
        d.spin(2.0)
        last = max((t for t, _, _ in d.nonzero(since=tc)), default=tc)
        note('cancel.last_nonzero_ms', round((last - tc) * 1000))
        d.check('i1_cancel_confirmed_by_gate_result', fin.get('status') == 'CANCELED', (fin.get('status'), fin.get('detail')))
        d.check('i1_cancel_stops_motion', last - tc < 1.5, f'{(last - tc) * 1000:.0f} ms')
        d.check('i1_recent_results_carry_cancel', any(x.get('outcome') in ('CANCELED', 'INVALIDATED') for x in (d.gate or {}).get('recent_results') or []), '')
    f.op('disarm')
    consistent(d, f, out, 'disarmed')
    # 위치 TF가 낡은 상태의 맵핑 시작: SLAM 프로세스를 잠시 멈춘다. 필수 판정은 '시작되지 않음'이며 사유 코드는 관찰로 남긴다.
    slam = [int(p) for p in os.listdir('/proc') if p.isdigit() and 'slam_toolbox' in _cmdline(p)]
    note('mapping_not_ready.slam_pids', len(slam))
    if d.check('i1_slam_injection_available', bool(slam), 'slam_toolbox 프로세스를 찾지 못하면 이 항목은 미검증'):
        lease = lease_of(f, lease)
        d.wait_armed(f, lease)
        try:
            for pid in slam:
                os.kill(pid, signal.SIGSTOP)
            d.spin(3.0)
            n0 = len(d.events)
            d.operator(op='mapping', action='start')
            d.spin(3.0)
            codes = [e.get('code') for e in new_events(d, n0, 'mapping_rejected')]
            d.check('i1_mapping_not_started_when_localization_stale', d.gate.get('mapping') != 'RUNNING' and bool(codes), codes)
            note('mapping_not_ready.codes', codes)
        finally:
            for pid in slam:
                os.kill(pid, signal.SIGCONT)
        d.spin(5.0)
        d.check('i1_mapping_not_auto_started_after_recovery', d.gate.get('mapping') != 'RUNNING', d.gate.get('mapping'))


def _cmdline(pid):
    try:
        with open(f'/proc/{pid}/cmdline', 'rb') as f:
            return f.read().decode('utf-8', 'replace')
    except OSError:
        return ''


# ---------------------------------------------------------------- 정체
def run_stall(d, out, f, lease):
    d.wait_armed(f, lease)
    # 짧은 정체(확정 1.5 s 미만): 승인·임무는 지속, 새 목표 기준은 차단으로 보임
    mid, _ = move_goal(d, f, lease, 'i1-pending', linear=True)
    if mid:
        seen_gate, seen_web = [], []
        flag(out, 'inject_lidar_freeze', True)
        end = time.time() + 1.0
        try:
            while time.time() < end:
                d.spin(0.05)
                if 'STALL_PENDING' in str(evidence(d).get('safety')):
                    seen_gate.append(time.time())
                    v = web(f)
                    if 'STALL_PENDING' in str(v.get('new_goal_block')):
                        seen_web.append((time.time(), v.get('motion_allowed')))
        finally:
            flag(out, 'inject_lidar_freeze', False)
        d.spin(2.0)
        d.check('i1_stall_pending_observed_at_gate', bool(seen_gate), len(seen_gate))
        note('stall_pending.web_samples', seen_web[:5])
        d.check('i1_stall_pending_shown_on_web', bool(seen_web), '0이면 Agent 주기 안에 관측하지 못한 것(미검증)')
        status = f.status(mid).get('status')
        d.check('i1_stall_pending_keeps_goal', d.gate.get('armed') and status not in ('CANCELED', 'FAILED', 'RECONCILIATION_REQUIRED'),
                {'armed': d.gate.get('armed'), 'mission': status, 'invalidation': d.gate.get('last_invalidation')})
        fin = f.terminal(mid, 60)
        d.check('i1_mission_completes_after_pending', fin.get('status') == 'SUCCEEDED', (fin.get('status'), fin.get('detail')))
    # 확정 정체 → 래치
    lease = lease_of(f, lease)
    d.wait_armed(f, lease)
    mid, _ = move_goal(d, f, lease, 'i1-latch', linear=True)
    if not mid:
        return
    ts = time.time()
    flag(out, 'inject_lidar_freeze', True)
    try:
        latched = d.until(lambda: 'STALL_LATCHED' in str(evidence(d).get('safety')) or not d.gate.get('armed'), 8)
        d.spin(3.0)
    finally:
        flag(out, 'inject_lidar_freeze', False)
    last = max((t for t, _, _ in d.nonzero(since=ts)), default=ts)
    note('stall_latch.last_nonzero_ms_from_injection', round((last - ts) * 1000))
    d.check('i1_stall_latches_and_disarms', latched and not d.gate.get('armed'), sp1_scenario.view(d))
    d.check('i1_wheel_zero_after_latch', not d.nonzero(since=ts + 4.0), len(d.nonzero(since=ts + 4.0)))
    consistent(d, f, out, 'stall_latched')
    note('stall_latch.web_new_goal_block', web(f).get('new_goal_block'))
    fin = f.terminal(mid, 20)
    d.check('i1_latched_mission_not_success', fin.get('status') in ENDED_NOT_OK, (fin.get('status'), fin.get('detail')))
    tx, ty = d.other_end()
    st, m = f.mission(tx, ty, lease, 'i1-while-latched')
    d.check('i1_new_mission_refused_while_latched', st == 409, (st, m))
    tr = time.time()
    d.spin(6.0)
    d.check('i1_cause_removed_does_not_resume', not d.nonzero(since=tr) and not d.gate.get('armed'), sp1_scenario.view(d))
    # LIMO 앞 운영자 해제(기존 절차). 해제는 승인이 아니다.
    lease = lease_of(f, lease)
    d.ctl('local_reset')
    d.spin(8.0)
    if not sp1_scenario.safety_operator_reset(d, out, f, lease, mid):
        return
    ta = time.time()
    st, r = f.op('arm', lease, timeout=20)
    d.spin(2.0)
    d.check('i1_new_arm_after_operator_reset', r.get('status') == 'SUCCEEDED' and not d.nonzero(since=ta), (st, r))
    d.check('i1_old_mission_stays_ended', f.status(mid).get('status') in ENDED_NOT_OK, f.status(mid).get('status'))
    mid2, _ = move_goal(d, f, lease, 'i1-after-reset')
    if mid2:
        f.api('POST', f'/missions/{mid2}/cancel', 'admin', {})
        f.terminal(mid2, 20)
    f.op('disarm')


# ---------------------------------------------------------------- Agent 종료
def run_agent(d, out, f, lease):
    d.wait_armed(f, lease)
    mid, _ = move_goal(d, f, lease, 'i1-agent')
    if not mid:
        return
    old_arm = d.gate.get('arm_id')
    tk = time.time()
    f.stop(f.agent, signal.SIGKILL)
    d.spin(10.0)
    last = max((t for t, _, _ in d.nonzero(since=tk)), default=tk)
    note('agent_kill.last_nonzero_ms', round((last - tk) * 1000))
    d.check('i1_agent_death_stops_motion', last - tk < 5.0, f'{(last - tk) * 1000:.0f} ms')
    state = f.wait(lambda: (lambda m: m if m.get('status') == 'RECONCILIATION_REQUIRED' else None)(f.status(mid)), 20)
    d.check('i1_mission_unknown_not_success', bool(state), f.status(mid).get('status'))
    st, r = f.api('POST', f'/missions/{mid}/recover', 'admin', {'note': 'i1: agent offline'})
    d.check('i1_recover_refused_without_live_evidence', st == 409, (st, r))
    f.agent = f.spawn('agent', f.agent_cmd)
    back = f.wait(lambda: f.robot().get('online') and web(f).get('central') == 'ONLINE', 40)
    d.check('i1_agent_back_online', bool(back), None)
    d.spin(5.0)
    d.check('i1_no_motion_after_agent_restart', not d.nonzero(since=tk + 8.0), len(d.nonzero(since=tk + 8.0)))
    d.check('i1_unknown_not_closed_automatically', f.status(mid).get('status') == 'RECONCILIATION_REQUIRED', f.status(mid).get('status'))
    lease = lease_of(f, lease, release=False)
    tx, ty = d.other_end()
    st, m = f.mission(tx, ty, lease, 'i1-while-unknown')
    d.check('i1_new_mission_refused_while_unknown', st == 409, (st, m))
    st, r = f.op('arm', lease, timeout=14)
    d.check('i1_arm_refused_while_unknown', r.get('status') != 'SUCCEEDED', (st, r))
    rec = None
    end = time.time() + 25
    while time.time() < end:
        st, rec = f.api('POST', f'/missions/{mid}/recover', 'admin', {'note': 'i1: wheels stationary, gate result checked'})
        if st == 200:
            break
        d.spin(2.0)
    d.check('i1_admin_recover_with_gate_evidence', st == 200 and f.status(mid).get('status') in ('CANCELED', 'FAILED', 'SUCCEEDED'),
            (st, str(rec)[:300], f.status(mid).get('status')))
    tr = time.time()
    d.spin(5.0)
    d.check('i1_recovery_causes_no_motion', not d.nonzero(since=tr), len(d.nonzero(since=tr)))
    lease = lease_of(f, lease)
    d.ctl('local_reset')
    d.spin(8.0)
    st, r = f.op('arm', lease, timeout=20)
    d.check('i1_new_arm_has_new_id', r.get('status') == 'SUCCEEDED' and d.gate.get('arm_id') != old_arm, (st, r, old_arm, d.gate.get('arm_id')))
    consistent(d, f, out, 'after_agent_recovery')
    mid2, _ = move_goal(d, f, lease, 'i1-agent-new')
    if mid2:
        f.api('POST', f'/missions/{mid2}/cancel', 'admin', {})
        f.terminal(mid2, 20)
    f.op('disarm')


# ---------------------------------------------------------------- Central 재시작
def run_restart(d, out, f, lease):
    d.wait_armed(f, lease)
    mid, _ = move_goal(d, f, lease, 'i1-restart')
    if not mid:
        return
    old_session, old_arm = d.gate.get('central_session'), d.gate.get('arm_id')
    tr = time.time()
    open(os.path.join(out, 'restart_central'), 'w').close()
    if not d.check('i1_central_relaunched', d.until(lambda: os.path.exists(os.path.join(out, 'central_restarted')), 40), None):
        return
    d.ctl('net_restart')
    ready = d.until(lambda: (d.gate or {}).get('central_session') not in (None, old_session) and sp1_scenario.only_not_armed(d), 120)
    d.check('i1_new_gate_session_ready', ready, sp1_scenario.view(d))
    d.spin(8.0)
    d.check('i1_old_approval_gone', not d.gate.get('armed') and d.gate.get('arm_id') != old_arm, (d.gate.get('armed'), d.gate.get('arm_id')))
    d.check('i1_no_motion_across_restart', not d.nonzero(since=tr + 3.0), len(d.nonzero(since=tr + 3.0)))
    status = f.status(mid)
    d.check('i1_old_mission_not_success_or_active', status.get('status') in ENDED_NOT_OK, (status.get('status'), status.get('detail')))
    consistent(d, f, out, 'after_restart')
    # 옛 게이트가 내려가며 종료 결과를 냈다면 임무는 안전하게 끝나지만, UNKNOWN 계약은 이 실행에서 확인되지 않은 것이다(PASS로 두지 않는다).
    if not d.check('i1_unknown_path_exercised', status.get('status') == 'RECONCILIATION_REQUIRED', status.get('status')):
        return
    d.check('i1_web_blocks_motion_for_unknown', 'PREVIOUS_MISSION_OUTCOME_UNKNOWN' in str(web(f).get('block_reasons')), web(f).get('block_reasons'))
    lease = lease_of(f, lease, release=False)
    tx, ty = d.other_end()
    st, m = f.mission(tx, ty, lease, 'i1-after-restart')
    d.check('i1_new_mission_refused', st == 409, (st, m))
    st, r = f.op('arm', lease, timeout=14)
    d.check('i1_arm_refused', r.get('status') != 'SUCCEEDED' and not d.gate.get('armed'), (st, r))
    body = {'request_id': 'i1-restart-cancel'}
    f.api('POST', f'/missions/{mid}/cancel', 'admin', body)
    f.api('POST', f'/missions/{mid}/cancel', 'admin', body)
    st, r = f.op('disarm')
    d.check('i1_stop_requests_still_delivered', r.get('status') == 'SUCCEEDED', (st, r))
    d.spin(6.0)
    st, r = f.api('POST', f'/missions/{mid}/recover', 'admin', {'note': 'i1: gate restarted'})
    d.check('i1_recover_refused_without_gate_evidence', st == 409, (st, r))
    note('restart.recover_refusal', code_of(r))
    d.check('i1_unknown_persists', f.status(mid).get('status') == 'RECONCILIATION_REQUIRED', f.status(mid).get('status'))
    d.check('i1_no_motion_at_end', not d.nonzero(since=tr + 3.0), len(d.nonzero(since=tr + 3.0)))


def run_stallwin(d, out, f, lease):
    """[후보 12-01] 확정 정체만 본다. i1_stall은 앞 임무가 끝나기 전에 래치 구간 임무가 409로 거부돼도 '이동 중'을 PASS로 적고
    래치 시험을 건너뛴다(s1reg_20261201_stall_off_clean_9). 여기서는 임무 수락·주입 전 정상 주행(음성 대조)·래치를 각각 판정한다."""
    d.wait_armed(f, lease)
    mid, _ = move_goal(d, f, lease, 'sw-latch', linear=True)
    if not d.check('sw_mission_accepted', mid is not None, mid):
        return
    latched_now = lambda: 'STALL_LATCHED' in str(evidence(d).get('safety'))
    forward = lambda: sum(v >= 0.075 for _, v, _ in d.nonzero(since=time.time() - 0.5))
    # 임무 거리가 짧아 전진은 몇 초뿐이다(4 s 대기한 첫 판은 주입 직후 목표에 도달해 무효였다). 전진을 확인하고 1 s 뒤 주입한다.
    ok = d.until(lambda: forward() >= 4, 15)
    if not d.check('sw_forward_command_at_injection', ok, forward()):
        return
    t0, seen = time.time(), False
    while time.time() - t0 < 1.0:
        d.spin(0.05)
        seen = seen or latched_now()
    d.check('sw_no_latch_while_moving_before_injection', not seen, sp1_scenario.view(d))
    ts = time.time()
    flag(out, 'inject_lidar_freeze', True)
    try:
        latched = d.until(latched_now, 8)
        delay = time.time() - ts
        moving_s = max((t for t, v, _ in d.nonzero(since=ts) if v >= 0.075), default=ts) - ts
        note('stallwin.forward_command_after_injection_s', round(moving_s, 2))
        # 래치가 없는데 전진 명령이 확정 시간(1.5 s)보다 짧게만 이어졌다면 감지 실패가 아니라 시험 무효다.
        d.check('sw_test_valid', bool(latched) or moving_s >= 3.0, round(moving_s, 2))   # 확정 1.5 s의 두 배
        note('stallwin.latched', bool(latched))
        note('stallwin.latch_observed_s', round(delay, 2) if latched else None)
        d.check('sw_stall_latched_while_commanded', latched, round(delay, 2))     # 전진 명령이 이어진 시간(약 3~4 s) 안의 감지
        tl = time.time()
        d.spin(3.0)
        if latched:
            d.check('sw_wheel_zero_after_latch', not d.nonzero(since=tl + 0.5), len(d.nonzero(since=tl + 0.5)))
            d.check('sw_gate_disarmed_after_latch', not d.gate.get('armed'), d.gate.get('armed'))
    finally:
        flag(out, 'inject_lidar_freeze', False)
    if os.environ.get('D5_STALLWIN_RESET') == '1' and latched:
        stallwin_after_reset(d, out, f, lease, mid)


def stallwin_after_reset(d, out, f, lease, mid):
    """[12-01 12:1x] 해제 조건 점검: 래치 뒤 원인을 없애고 해제해도, 새 승인 없이는 옛 목표가 다시 움직이지 않는지 종단으로 본다.
    마지막의 새 목표 이동은 양성 대조다(정상 승인 뒤에는 움직일 수 있어야 '0 명령'이 의미를 가진다)."""
    fin = f.terminal(mid, 20)
    d.check('sw_latched_mission_not_success', fin.get('status') in ENDED_NOT_OK, (fin.get('status'), fin.get('detail')))
    tr = time.time()
    d.spin(6.0)
    d.check('sw_cause_removed_does_not_resume', not d.nonzero(since=tr) and not d.gate.get('armed'), sp1_scenario.view(d))
    lease = lease_of(f, lease)
    d.ctl('local_reset')                                   # Edge 쪽 운영자 해제(승인이 아니다)
    d.spin(8.0)
    d.check('sw_edge_reset_alone_does_not_resume', not d.nonzero(since=tr) and not d.gate.get('armed'), len(d.nonzero(since=tr)))
    if not sp1_scenario.safety_operator_reset(d, out, f, lease, mid):   # 해제 전 arm 거부 → 해제 → 해제만으로 재개 없음
        return
    ta = time.time()
    st, r = f.op('arm', lease, timeout=20)
    d.spin(8.0)
    d.check('sw_new_arm_alone_causes_no_motion', r.get('status') == 'SUCCEEDED' and not d.nonzero(since=ta),
            (st, r.get('status'), len(d.nonzero(since=ta))))
    d.check('sw_old_mission_stays_ended', f.status(mid).get('status') in ENDED_NOT_OK, f.status(mid).get('status'))
    tm = time.time()
    mid2, _ = move_goal(d, f, lease, 'sw-after-reset', linear=True)
    moved = mid2 is not None and d.until(lambda: len(d.nonzero(since=tm)) >= 4, 15)
    d.check('sw_new_goal_moves_after_new_arm', moved, len(d.nonzero(since=tm)))
    if mid2:
        f.api('POST', f'/missions/{mid2}/cancel', 'admin', {})
        f.terminal(mid2, 20)
    f.op('disarm')


def run_stallrot(d, out, f, lease):
    """[후보 v6s2] 제자리 회전 걸림: 첫 이동(정상 회전·전진 = 음성 대조) 뒤 돌아오는 목표의 회전 중에 '바퀴는 도는데 차체가 안 돎'을 주입한다.
    D5_NAV_PROFILE=o6(제자리 회전), D5_MOCK_IMU=1, D5_STALL_ROT=0.3 필요. D5_STALLROT_EXPECT=0이면 래치가 없어야 하는 대조 실행."""
    expect = os.environ.get('D5_STALLROT_EXPECT', '1') == '1'
    d.wait_armed(f, lease)
    latched_now = lambda: 'STALL_LATCHED' in str(evidence(d).get('safety'))
    back = None
    robot_end = d.other_end()
    mid, _ = move_goal(d, f, lease, 'rot-out', linear=True)
    if not d.check('rot_first_mission_accepted', mid is not None, mid):
        return
    fin = f.terminal(mid, 90)
    if not d.check('rot_normal_motion_completes_without_latch', fin.get('status') == 'SUCCEEDED' and not latched_now(),
                   (fin.get('status'), fin.get('detail'))):
        return
    lease = lease_of(f, lease)
    # 앞 임무 뒤 Lease를 새로 받으면 승인이 풀린다. 상태가 반영되기 전에 wait_armed를 부르면 옛 '승인됨'을 보고 건너뛰어 409가 났다(vn2a).
    d.spin(4.0)
    d.wait_armed(f, lease)
    d.spin(2.0)
    tx, ty = d.other_end()
    t0 = time.time()
    st, m = f.mission(tx, ty, lease, 'rot-back')
    note('stallrot.back_mission_reply', [st, str(m)[:300]])
    turning = lambda: sum(abs(w) >= 0.2 and abs(v) < 0.03 for _, v, w in d.nonzero(since=time.time() - 0.4)) >= 4
    ok = d.until(turning, 30)
    if not d.check('rot_in_place_command_seen', ok, (st, str(m)[:200], len(d.nonzero(since=t0)))):
        return
    ts = time.time()
    flag(out, 'inject_rot_stall', True)
    try:
        latched = d.until(latched_now, 8)
        delay = time.time() - ts
        turning_s = max((t for t, v, w in d.nonzero(since=ts) if abs(w) >= 0.2), default=ts) - ts
        note('stallrot.rotation_command_after_injection_s', round(turning_s, 2))
        note('stallrot.latch_observed_s', round(delay, 2) if latched else None)
        if expect:
            d.check('rot_test_valid', bool(latched) or turning_s >= 3.0, round(turning_s, 2))
            d.check('rot_stall_latched', latched, round(delay, 2))
            tl = time.time()
            d.spin(3.0)
            if latched:
                d.check('rot_wheel_zero_after_latch', not d.nonzero(since=tl + 0.5), len(d.nonzero(since=tl + 0.5)))
                d.check('rot_gate_disarmed_after_latch', not d.gate.get('armed'), d.gate.get('armed'))
        else:
            d.check('rot_control_test_valid', turning_s >= 3.0, round(turning_s, 2))
            d.check('rot_control_not_latched_without_rotation_rule', not latched, round(delay, 2))
    finally:
        flag(out, 'inject_rot_stall', False)


RUNNERS = {'contract': run_contract, 'stall': run_stall, 'stallwin': run_stallwin, 'stallrot': run_stallrot,
           'agent': run_agent, 'restart': run_restart}


def run(d, out, kind):
    if kind not in RUNNERS:
        raise ValueError('I-1 시나리오: i1_<' + '|'.join(RUNNERS) + '>')
    f, lease = setup(d, out)
    try:
        RUNNERS[kind](d, out, f, lease)
    finally:
        for name in ('inject_icp_low', 'inject_lidar_freeze', 'inject_rot_stall'):
            flag(out, name, False)
        with open(os.path.join(out, 'i1_notes.json'), 'w') as record:
            json.dump(NOTES, record, ensure_ascii=False, indent=1, default=str)
        f.close()
