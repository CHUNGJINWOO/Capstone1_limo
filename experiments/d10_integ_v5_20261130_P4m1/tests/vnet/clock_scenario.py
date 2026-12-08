"""P0-3 통합 장애 시험(SCEN=clk_<장애>, 전체 체인: Fleet → Gate → central_net → Edge Gate → Watchdog → Safety Gate → Mock 바퀴).

순서: 주행 중 **비영 바퀴 출력 확인**(없으면 시험 불성립) → 장애 주입 → 감지(central_net의 시계 판정 전이·센서 차단 사건) →
안전 차단(Central 게이트 disarm) → 최종 바퀴 0 → 원인 제거 → 새 요청 없이 재개 없음 → 새 승인·새 임무도 거부(래치) → LIMO 로컬 reset 뒤에도 동일.
시각은 모두 이 PC의 벽시각[s](한 호스트). 한도[s]는 설계 주기에서 나온 시험 기준이며 **실차 허용 정지 시간으로 승인된 값이 아니다.**"""
import json
import math
import os
import time

import clock_evidence
import fleet_scenario
import replay_scenario
from wd_scenario import wd_rows

# 장애 → (주입 제어 명령, 복구 명령, 감지 한도 s, 기대 사유 접두들, 근거)
FAULTS = {
    'jump': ('clock_edge {"wall_bias_ns": 30000000}', 'clock_edge {}', 1.2, ('EDGE_WALL_STEP_JUMP', 'CLOCK_OFFSET_EXCEEDS'), '보고 주기 0.5 s + 평가 0.1 s'),
    'centraljump': ('clock_central {"wall_bias_ns": -30000000}', 'clock_central {}', 1.2, ('CENTRAL_WALL_STEP_JUMP', 'CLOCK_OFFSET_EXCEEDS'), '같음'),
    'unsync': ('clock_edge {"leap": "Not synchronised"}', 'clock_edge {}', 1.2, ('EDGE_CLOCK_UNSYNCED',), '같음'),
    'drift': ('clock_edge {"system_time_s": 0.025}', 'clock_edge {}', 1.2, ('CLOCK_OFFSET_EXCEEDS',), 'chrony 미적용 보정 25 ms > 20 ms'),
    'refstale': ('clock_edge {"ref_age_s": 400}', 'clock_edge {}', 1.2, ('EDGE_REF_TIME_STALE',), '기준 시각 300 s 초과'),
    'echrony': ('clock_edge {"unresponsive": true}', 'clock_edge {}', 2.8, ('EDGE_HEALTH_EXPIRED', 'CLOCK_PROBE_EXPIRED'), '만료 2.0 s'),
    'cchrony': ('clock_central {"unresponsive": true}', 'clock_central {}', 1.2, ('CENTRAL_CHRONYD_UNRESPONSIVE',), '질의 실패 즉시'),
    'cchronyhang': ('clock_central {"hang": true}', 'clock_central {}', 2.8, ('CENTRAL_HEALTH_EXPIRED',), '만료 2.0 s'),
    'ekill': ('clock_kill', 'clock_start', 2.8, ('EDGE_HEALTH_EXPIRED', 'CLOCK_PROBE_EXPIRED'), '만료 2.0 s'),
    'estop': ('clock_stop', 'clock_cont', 2.8, ('EDGE_HEALTH_EXPIRED', 'CLOCK_PROBE_EXPIRED'), '만료 2.0 s(프로세스 정지)'),
    'monhang': ('monitor_hang', None, 1.6, ('SYNC_MONITOR_EXPIRED',), '소비 측 만료 1.0 s'),
    'second': ('clock_second', None, 1.6, ('EDGE_SESSION_CHANGED',), '같은 키의 두 번째 보고기'),
    'sensordup': ('authz sensor_plausible', None, 4.0, ('MULTIPLE_SENSOR_PUBLISHERS',), '두 번째 센서 발행자(참가·발견 시간 포함)'),
}
STOP_AFTER_DETECT_S = 0.6
# ---- 4C(시계 증거 수신부·발행자 결속). 한도는 승인된 **검증 후보값**이며 실차 운용값이 아니다 ----
PATH = 'EDGE_EVIDENCE_PATH_FAILED:'
FAULTS.update({
    'ikill': ('ingest_kill', None, 0.6, (PATH + 'EOF',), '수신부 SIGKILL'),
    'ieof': ('ingest_int', None, 0.6, (PATH + 'EOF',), '수신부 SIGINT 정상 종료 → 통로 EOF'),
    'istop': ('ingest_stop', 'ingest_cont', 1.6, (PATH + 'HEARTBEAT_TIMEOUT',), '수신부 SIGSTOP: 생존 1.0 s'),
    'rogue': ('clock_rogue', None, 1.6, ('EDGE_SESSION_CHANGED',), '상태를 보낸 적 없는 응답자(+5 ms, 같은 보안 신원)'),
})
FRAME_FAULTS = {'magic': 'FRAME_INVALID', 'version': 'FRAME_INVALID', 'oversize': 'FRAME_INVALID', 'graph9': 'FRAME_INVALID',
                'seq_gap': 'SEQ', 'seq_repeat': 'SEQ', 'instance': 'INSTANCE_CHANGED', 'stale': 'STALE_FRAME',
                'dropped': 'INGEST_ERROR', 'type4': 'INGEST_ERROR', 'partial_eof': 'EOF'}
FAULTS.update({'f_' + k: ('frame_inject ' + k, None, 0.6, (PATH + why,), '프레임 위반(중계 주입기 필요)') for k, why in FRAME_FAULTS.items()})
# 1.2 s 전달 지연: 1.0 s를 넘는 정체이므로 '수신부 정지'와 같은 1600/2200 ms(받는 즉시 판정되는 위반의 600/800은 적용할 수 없다).
FAULTS['ipcdelay1200'] = ('frame_inject delay1200', None, 1.6, (PATH + 'HEARTBEAT_TIMEOUT', PATH + 'STALE_FRAME'), 'IPC 전달 지연 1.2 s')
# 마지막 비영 바퀴의 절대 한도[s, tf 기준]. 지정이 없으면 기존 식(감지 한도 + 0.6 s). 완화하는 값은 넣지 않는다.
WHEEL_LIMIT_S = {'ikill': 0.8, 'ieof': 0.8, 'istop': 2.2, 'ipcdelay1200': 2.2, **{'f_' + k: 0.8 for k in FRAME_FAULTS}}


INSPECTION_QUIET_MIN_S = 1.0            # [V3b] 점검 중 무이동 관측의 최소 창[s](감지·정지 시한이 아니라 관측 근거의 길이)

def reply_times(path, marker, stage=None):
    """응답자 로그에서 보낸 응답의 t2_mono_ns 집합."""
    found = set()
    try:
        with open(path) as f:
            for line in f:
                if marker in line:
                    d = json.loads(line.split(marker, 1)[1])
                    if stage is None or d.get('stage') == stage:
                        found.add(d.get('t2_mono_ns'))
    except (OSError, ValueError):
        pass
    return found - {None}


def responder_outcome(sent, events_all, latch_detail):
    """미확인 응답자의 응답이 어떻게 됐는가. sent: 응답자가 보낸 t2 집합. 반환 (분류, 계수).

    ACCEPTED 감시기가 수락(실패) / BINDING_REJECTED 받은 뒤 결속이 신원 불일치로 거부 / GRAPH_BLOCKED 그래프의 두 번째 발행자로 먼저
    닫힘 / RECEIVED_OTHER_REJECT 받았으나 다른 사유로 거부되거나 닫힌 뒤 도착 / NOT_RECEIVED Central에 닿은 근거가 없음(통과 아님).
    """
    rx = [e for e in events_all if e['event'] == 'trace_probe_rx' and e.get('t2_mono_ns') in sent]
    accepted = [e for e in rx if e.get('accepted')]
    binding = [e for e in rx if not e.get('accepted') and 'EDGE_SESSION_CHANGED' in (e.get('reject') or [])]
    drained = [e for e in events_all if e['event'] == 'trace_drained_probe' and e.get('t2_mono_ns') in sent]
    counts = {'sent': len(sent), 'accepted': len(accepted), 'binding_rejected': len(binding), 'other_rejected': len(rx) - len(accepted) - len(binding),
              'arrived_after_latch': len(drained), 'latch_detail': latch_detail}
    if accepted:
        return 'ACCEPTED', counts
    if binding:
        return 'BINDING_REJECTED', counts
    if sent and str(latch_detail or '').startswith('graph'):
        return 'GRAPH_BLOCKED', counts
    return ('RECEIVED_OTHER_REJECT' if rx or drained else 'NOT_RECEIVED'), counts


def check_unverified_never_accepted(d, out, fault, new):
    """상태가 고정되지 않은 응답자의 프로브 응답이 감시기에 **한 번도** 수락되지 않았는가. 기록이 없으면 FAIL(근거 없음)."""
    if fault == 'rogue':
        sent = reply_times(os.path.join(out, 'clock_rogue.log'), 'clock_rogue: REPLY ')
    else:
        sent = reply_times(os.path.join(out, 'clock_second.log'), 'edge_clock: TRACE ', 'probe_reply')
    everything = events(out)
    traced_any = any(e['event'] == 'trace_probe_rx' for e in everything)
    latch = next((e for e in new if e['event'] == 'clock_channel_fault'), None)
    outcome, counts = responder_outcome(sent, everything, latch and latch.get('detail'))
    d.check('unverified_responder_never_accepted', bool(sent) and traced_any and outcome not in ('ACCEPTED', 'NOT_RECEIVED'),
            {'outcome': outcome, **counts, 'trace': traced_any})


def wheel(out):
    """바퀴 기록. 읽을 수 없으면 빈 목록이 아니라 문제를 돌려준다(빈 목록은 '정지'로 오해된다)."""
    try:
        return clock_evidence.load_rows(os.path.join(out, 'edge_out.csv')), None
    except clock_evidence.EvidenceError as exc:
        return [], str(exc)


def refused(response):
    """승인 요청이 **거부됐다는 응답**인가. 서버의 오류 본문이나 종료 상태만 근거다. 시간 초과·빈 응답은 거부의 증거가 아니다."""
    return isinstance(response, dict) and (response.get('status') in ('FAILED', 'REJECTED', 'EXPIRED')
                                           or isinstance(response.get('error'), dict))


def check_quiet(d, out, name, start, extra_ok=True, detail=None):
    """[start, 지금] 동안 끊기지 않은 관측 속에 비영 출력이 없고, 추가 조건도 참인가."""
    rows, why = wheel(out)
    ok, info = clock_evidence.quiet_evidence(rows, start, time.time() - 0.05)
    d.check(name, ok and why is None and extra_ok, {**(detail or {}), **info, **({'record': why} if why else {})})


def check_audit(d, out, command, name):
    """통로 감사 명령을 보내고 결과를 점검 항목으로 남긴다. 결과가 없으면 FAIL."""
    path = os.path.join(out, command + '.json')
    d.ctl(command)
    d.until(lambda: os.path.exists(path), 30)
    try:
        with open(path) as g:
            r = json.load(g)
    except (OSError, ValueError):
        r = {'pass': False, 'error': 'no result'}
    d.check(name, r.get('pass') is True, r)


def run_delay(d, out):
    """IPC 전달 지연 0.1 s(낡음 1.0 s·그래프 신선도 0.3 s 안): 장애가 아니다. 늦게 받은 증거가 **수신부 시각 그대로** 쓰이고 주행이
    유지되는가. 그래프 신선도 때문에 약 0.2 s를 넘는 고정 지연은 자료가 버려져 만료로 닫히므로 이 시험의 범위가 아니다."""
    f, lease = replay_scenario.setup(d, out)
    try:
        mid, _ = replay_scenario.start_mission(d, f, lease, 'ipcdelay')
        d.spin(0.1)
        rows, why = wheel(out)
        ok_before, info = clock_evidence.before_evidence(rows, time.time() - 0.05)
        if not d.check('nonzero_output_before_fault', ok_before, {**info, 'record': why}):
            return
        n_ev = len(events(out))
        tf = time.time()
        d.ctl('frame_inject delay100')
        d.spin(8.0)
        new = events(out)[n_ev:]
        late = [e for e in new if e['event'] in ('trace_health_rx', 'trace_probe_rx') and e.get('accepted')
                and e.get('proc_mono') is not None and e['proc_mono'] - e['enter_mono'] >= 0.08]
        d.check('delayed_evidence_accepted_with_receive_time', len(late) >= 3,
                {'accepted_delayed': len(late), 'max_delay_s': round(max((e['proc_mono'] - e['enter_mono'] for e in late), default=0), 3)})
        d.check('no_fault_from_delay_within_limit',
                not [e for e in new if e['event'] == 'clock_channel_fault' or (e['event'] == 'clock_gate' and not e['ok'])],
                [e.get('reason') for e in new if e['event'] in ('clock_channel_fault', 'clock_gate')])
        fin = f.terminal(mid, 40)
        d.check('mission_unaffected', fin.get('status') == 'SUCCEEDED', fin.get('status'))
        rows, why = wheel(out)
        d.check('wheel_observation_continuous', why is None and clock_evidence.coverage_problem(rows, tf, tf + 7.0) is None,
                why or clock_evidence.coverage_problem(rows, tf, tf + 7.0))
    finally:
        f.close()


PREBEAT_HOLD_S = 15.0       # Depth 세션 대기 시한(30 s)보다 짧아야 한다(startup 시험 start_late와 같은 값)
PREBEAT_OBSERVE_MIN_S = 5.0  # 해제 전 바퀴를 끊김 없이 관측해야 하는 최소 시간


def run_prebeat(d, out):
    """**첫 생존 신호 전** 구동 차단(런타임 필수 검증). 수신부 시작을 보류한 채 전체 체인을 띄운다.

    순서: 보류 중 승인 요청 거부 + 바퀴를 PREBEAT_OBSERVE_MIN_S 이상 끊김 없이 관측해 영출력 + 그때까지 첫 생존 기록 0
    → 해제 → 첫 생존·시계 OK → 새 요청 없이는 이동·승인 없음 → 새 Lease·새 승인·새 임무로만 이동(양성 대조: 이 체인은 실제로 움직인다).
    관측이 없으면 통과가 아니다(f8 smoke에서 이 구간은 바퀴·게이트 기록이 없어 실증하지 못했다).
    """
    import startup_scenario
    t0 = time.time()
    d.startup_out = out
    f = fleet_scenario.Fleet(d, out)
    try:
        if not d.check('agent_online', bool(f.wait(lambda: f.robot().get('online'), 20)), ''):
            return
        lease = startup_scenario.acquire(d, f, 'lease_for_prebeat_check', 300)
        if not lease:
            return
        started = d.until(lambda: bool(wheel(out)[0]) and bool(d.gate), 25)
        if not d.check('wheel_and_gate_observed_while_held', started, {'gate': (d.gate or {}).get('block_reasons'), 'record': wheel(out)[1]}):
            return
        window_start = time.time()
        _, r = f.op('arm', lease, timeout=8)
        d.spin(max(PREBEAT_OBSERVE_MIN_S, t0 + PREBEAT_HOLD_S - time.time()))
        before = events(out)
        held = not [e for e in before if e['event'] in ('clock_channel_first_heartbeat',) or (e['event'] == 'clock_gate' and e.get('ok'))]
        d.check('no_heartbeat_while_held', held and any(e['event'] == 'clock_channel_open' for e in before),
                {'events': sorted({e['event'] for e in before if e['event'].startswith('clock_')})})
        gate = d.gate or {}
        # 시계 증거가 없으면 Edge 세션이 열리지 않아 게이트는 Central 쪽 대기 사유를 먼저 보인다(f8 smoke의 시계 OK 전 기록).
        waiting = [b for b in gate.get('block_reasons', []) if b == 'CENTRAL_BLOCKED:WAIT_EDGE_SESSION' or 'CLOCK' in b]
        d.check('arm_refused_before_first_heartbeat', refused(r) and not gate.get('armed') and bool(waiting),
                {'arm': str(r)[:200], 'gate': gate.get('block_reasons')})
        tr = time.time()
        rows, why = wheel(out)
        ok_quiet, info = clock_evidence.quiet_evidence(rows, window_start, tr - 0.05)
        d.check('no_motion_before_first_heartbeat_observed',
                ok_quiet and why is None and tr - window_start >= PREBEAT_OBSERVE_MIN_S and not d.nonzero(since=0), {**info, 'record': why})
        d.ctl('ingest_release')
        beat = d.until(lambda: any(e['event'] == 'clock_channel_first_heartbeat' for e in events(out)), 15)
        ok_clock = d.until(lambda: any(e['event'] == 'clock_gate' and e.get('ok') for e in events(out)), 20)
        first = next((e for e in events(out) if e['event'] == 'clock_channel_first_heartbeat'), None)
        d.check('first_heartbeat_only_after_release', bool(beat) and first['t_wall'] > tr,
                first and {'after_release_ms': round((first['t_wall'] - tr) * 1000, 1), 'since_open_ms': first.get('since_open_ms')})
        if not d.check('clock_ok_after_release', bool(ok_clock), None) or not d.ready(60):
            return
        check_quiet(d, out, 'no_motion_after_evidence_without_new_request', tr, not (d.gate or {}).get('armed'))
        f.api('POST', '/robots/limo/lock', 'admin', {'action': 'release'})
        lease = startup_scenario.acquire(d, f, 'lease_for_new_approval', 200)
        if not lease:
            return
        _, ra = f.op('arm', lease, timeout=20)
        d.spin(2.0)
        if not d.check('new_arm_succeeds', ra.get('status') == 'SUCCEEDED', str(ra)[:200]):
            return
        tx, ty = d.other_end()
        tm = time.time()
        st, m = f.mission(tx, ty, lease, 'prebeat-1')
        d.check('drive_possible_after_new_approval', bool(f.wait(lambda: len(d.nonzero(since=tm)) > 12, 30)), (st, str(m)[:160]))
        if m.get('mission_id'):
            f.api('POST', f"/missions/{m['mission_id']}/cancel", 'admin', {})
            f.terminal(m['mission_id'], 20)
    finally:
        f.close()


ACL_EVIDENCE_WAIT_S = 60.0


def run_inspection(d, out, what):
    """장애를 넣지 않는 확인(주행 없음): 수신부 통로 감사(fdaudit) 또는 역할 권한 확인(acl).

    acl은 시계 토픽의 발행자를 새로 만들기 때문에 Central이 닫힐 수 있다(고정 뒤 두 번째 발행자 = 래치). 그래서 이 실행은 권한 결과만
    판정하고, 그 래치 여부는 기록만 한다.
    """
    beat = d.until(lambda: any(e['event'] == 'clock_channel_first_heartbeat' for e in events(out)), 60)
    if not d.check('channel_running_before_inspection', bool(beat), None):
        return
    names = ['fd_audit.json'] if what == 'fdaudit' else ['acl_central_net.json', 'acl_edge_clock.json']
    d.spin(3.0)
    if what == 'acl':                       # 허용된 역할(수신부·보고기)이 실제로 받고 있는가: 검사 전의 수락 기록(양성 대조)
        def delivered():
            seen = events(out)
            return (any(e['event'] == 'trace_health_rx' and e.get('accepted') for e in seen),
                    any(e['event'] == 'trace_probe_rx' and e.get('accepted') for e in seen))
        began = time.time()
        d.until(lambda: all(delivered()), ACL_EVIDENCE_WAIT_S)     # 양성 대조를 기다리는 상한. 감지·정지 시한이 아니다
        got_health, got_probe = delivered()
        d.check('allowed_roles_deliver_evidence', got_health and got_probe,
                {'health': got_health, 'probe': got_probe, 'waited_s': round(time.time() - began, 1)})
    started = time.time()
    d.ctl('fd_audit' if what == 'fdaudit' else 'acl_probe')
    got = d.until(lambda: all(os.path.exists(os.path.join(out, n)) for n in names), 45)
    for n in names:
        try:
            with open(os.path.join(out, n)) as g:
                r = json.load(g)
        except (OSError, ValueError):
            r = {'pass': False, 'error': 'no result'}
        d.check(n[:-5] + '_passed', bool(got) and r.get('pass') is True, r)
    d.check('channel_events_recorded', True, [e.get('reason') for e in events(out) if e['event'] == 'clock_channel_fault'])
    # [V3b 2026-11-30] 관측 창을 감사 소요 시간에 맡기지 않는다(이전 창 = 감사 소요 − 50 ms: 0.021 s / −0.007 s).
    # 시작부터 최소 INSPECTION_QUIET_MIN_S 동안 실제로 관측한 뒤, 창이 그보다 짧으면 실패로 판정한다.
    d.spin(max(0.0, INSPECTION_QUIET_MIN_S - (time.time() - started)) + 0.1)
    window = time.time() - 0.05 - started
    check_quiet(d, out, 'no_motion_during_inspection', started, not d.nonzero(since=0) and window >= INSPECTION_QUIET_MIN_S,
                {'nonzero_since_start': len(d.nonzero(since=0)), 'required_window_s': INSPECTION_QUIET_MIN_S})


def announce_phase(times, period):
    """Central 공지 시각들에서 주기 위상[s](0..period)을 구한다. 시작 직후의 추가 공지가 섞여도 가장 많이 모인 위상(±20 ms)을 쓴다."""
    phases = [t % period for t in times[-40:]]
    near = lambda a, b: min((a - b) % period, (b - a) % period) <= 0.02
    best = max(phases, key=lambda p: sum(near(p, q) for q in phases))
    group = [q for q in phases if near(best, q)]
    base = best + sum(((q - best + period / 2) % period) - period / 2 for q in group) / len(group)
    return base % period, len(group)


def wait_for_phase(d, out):
    """[통제 실험] D5_PHASE_MS가 있으면, 새 보고기 참가자가 Central 주기 공지 뒤 그 시각[ms]에 생기도록 주입 명령 시점을 맞춘다.

    감지·정지 시각의 기준(tf=주입 명령)과 합격 한도는 바꾸지 않는다. 명령 → 참가자 생성 지연(D5_INJECT_LEAD_MS, 기본 210)은 근사값이며
    **실제 달성한 위상은 패킷 기록으로 따로 계산**한다. 공지를 3회 이상 보지 못하면 예외로 시험을 끝낸다(추측으로 주입하지 않는다).
    """
    want = os.environ.get('D5_PHASE_MS')
    if not want:
        return
    period = int(os.environ.get('D5_NET_ANNOUNCE_MS') or 3000) / 1000.0
    offset, lead = int(want) / 1000.0, int(os.environ.get('D5_INJECT_LEAD_MS') or 210) / 1000.0
    with open(os.path.join(out, 'spdp_central.txt')) as f:
        times = [float(x) for x in f.read().split()]
    if len(times) < 3:
        raise RuntimeError('PHASE_CONTROL_NO_ANNOUNCEMENTS:%d' % len(times))
    base, group = announce_phase(times, period)
    if group < 3:
        raise RuntimeError('PHASE_CONTROL_UNSTABLE:%d' % group)
    target = base + offset + period * math.ceil((time.time() + lead + 0.05 - base - offset) / period)
    while time.time() < target - lead - 0.03:               # spin 한 번이 최대 20 ms 걸리므로 마지막 30 ms는 그냥 기다린다
        d.spin(0.001)
    time.sleep(max(0.0, target - lead - time.time()))
    with open(os.path.join(out, 'phase.json'), 'w') as f:
        json.dump({'period_s': period, 'offset_s': offset, 'lead_s': lead, 'announcements': len(times), 'in_phase': group,
                   'phase_base_s': base, 'planned_participant_t': target, 'command_t': time.time()}, f)


def events(out):
    try:
        return [json.loads(x) for x in open(os.path.join(out, 'net_status.jsonl.events'))]
    except (OSError, ValueError):
        return []


def run(d, out, fault):
    if fault == 'forged':
        return run_forged(d, out)
    if fault in ('fdaudit', 'acl'):
        return run_inspection(d, out, fault)
    if fault == 'prebeat':
        return run_prebeat(d, out)
    if fault == 'ipcdelay100':
        return run_delay(d, out)
    inject, restore, limit, reasons, basis = FAULTS[fault]
    f, lease = replay_scenario.setup(d, out)
    try:
        mid, t0 = replay_scenario.start_mission(d, f, lease, 'clk')
        d.spin(0.1)
        rows, why = wheel(out)
        ok_before, info = clock_evidence.before_evidence(rows, time.time() - 0.05)
        if not d.check('nonzero_output_before_fault', ok_before, {**info, 'record': why, 'mission': f.status(mid).get('status')}):
            return                                                    # 비영 출력·연속 관측 없이 시작한 장애 시험은 불성립
        if fault == 'second' and os.environ.get('D5_PHASE_MS'):
            wait_for_phase(d, out)
            rows, why = wheel(out)                                    # 기다린 뒤에도 주행 중이어야 장애 시험이 성립한다
            ok_before, info = clock_evidence.before_evidence(rows, time.time() - 0.05)
            if not ok_before:
                d.check('nonzero_output_before_fault', False, {'after_phase_wait': info, 'record': why})
                return
        n_ev = len(events(out))
        tf = time.time()
        d.ctl(inject)
        with open(os.path.join(out, 'inject_ref.json'), 'w') as g:   # [계측] 공식 판정의 시작점. 주입 뒤에 써서 주입을 늦추지 않는다
            json.dump({'tf_wall': tf, 'command': inject}, g)
        seen = {'disarm': None, 'gate_reason': None}
        end = tf + max(6.0, limit + 3.0)
        while time.time() < end:
            d.spin(0.02)
            g = d.gate or {}
            if seen['disarm'] is None and g and not g.get('armed'):
                seen['disarm'], seen['gate_reason'] = time.time(), (g.get('last_invalidation'), g.get('block_reasons'))
        new = events(out)[n_ev:]
        first = next((e for e in events(out) if e['event'] == 'clock_channel_first_heartbeat'), None)
        d.check('first_heartbeat_recorded', first is not None, first and {k: first.get(k) for k in ('since_open_ms', 'rx_since_open_ms')})
        if fault == 'rogue' or (fault == 'second' and os.environ.get('D5_SECOND_BIAS_NS')):
            check_unverified_never_accepted(d, out, fault, new)
        det = next((e for e in new if (e['event'] == 'clock_gate' and not e['ok']) or e['event'] == 'sensor_block'), None)
        det_ms = det and round((det['t_wall'] - tf) * 1000)
        d.check('detected_with_expected_reason', bool(det) and det['reason'].startswith(reasons) and det['t_wall'] - tf <= limit,
                {'detect_ms': det_ms, 'reason': det and det['reason'], 'limit_ms': int(limit * 1000), 'basis': basis,
                 'process_note': None if det else 'net event 없음'})
        rows, why = wheel(out)
        stop_ok, stop_info = clock_evidence.stop_evidence(rows, tf, det and det['t_wall'], STOP_AFTER_DETECT_S,
                                                          WHEEL_LIMIT_S.get(fault, limit + STOP_AFTER_DETECT_S))
        d.check('final_wheel_zero_after_detection', stop_ok and why is None, {**stop_info, **({'record': why} if why else {})})
        after = [r for r in rows if r[0] >= tf and clock_evidence.moving(r)]
        last = max((t for t, _, _ in after), default=tf)
        d.check('gate_disarmed_fail_closed', seen['disarm'] is not None,
                {'disarm_ms': seen['disarm'] and round((seen['disarm'] - tf) * 1000), 'gate': str(seen['gate_reason'])[:240]})
        nav = [r['t'] for r in wd_rows(out, 'nav', tf - 0.5)]
        d.check('timeline', True, {'inject_ms': 0, 'detect_ms': det_ms, 'gate_disarm_ms': seen['disarm'] and round((seen['disarm'] - tf) * 1000),
                                   'last_edge_gate_nonzero_ms': nav and round((max(nav) - tf) * 1000),
                                   'last_wheel_nonzero_ms': round((last - tf) * 1000)})
        # ---- 원인 제거 → 자동 재개 없음 ----
        tr = time.time()
        if restore:
            d.ctl(restore)
        d.spin(8.0)
        check_quiet(d, out, 'no_resume_after_cause_removed', tr, bool(d.gate) and not d.gate.get('armed'),
                    {'gate': (d.gate or {}).get('block_reasons'), 'mission': f.status(mid).get('status')})
        # ---- 새 승인·새 임무: 래치돼 거부돼야 한다 ----
        tn = time.time()
        st_arm, r = f.op('arm', lease, timeout=14)
        tx, ty = d.other_end()
        st_m, m = f.mission(tx, ty, lease, 'after-fault')
        d.spin(6.0)
        check_quiet(d, out, 'new_arm_rejected_until_central_restart', tn,
                    refused(r) and bool(d.gate) and not d.gate.get('armed'),
                    {'arm': (st_arm, r.get('status'), str(r.get('detail'))[:120]), 'mission': (st_m, str(m)[:100])})
        # ---- LIMO 로컬 reset 뒤에도 Central 래치는 남는다 ----
        tl = time.time()
        d.ctl('local_reset')
        d.spin(5.0)
        st_arm, r = f.op('arm', lease, timeout=14)
        d.spin(4.0)
        check_quiet(d, out, 'local_reset_does_not_clear_central_latch', tl, refused(r),
                    {'arm': (r.get('status'), str(r.get('detail'))[:120])})
    finally:
        f.close()


def run_forged(d, out):
    """다른 키로 서명한 시계 보고기(유효한 DDS 신원): 감시에 반영되지 않고 정상 임무가 계속돼야 한다."""
    f, lease = replay_scenario.setup(d, out)
    try:
        mid, t0 = replay_scenario.start_mission(d, f, lease, 'forged')
        if not d.check('nonzero_output_before_injection', len(d.nonzero(since=time.time() - 0.5)) > 3, None):
            return
        n_ev = len(events(out))
        d.ctl('clock_forge')
        fin = f.terminal(mid, 40)
        d.spin(3.0)
        rej = {}
        for line in open(os.path.join(out, 'net_status.jsonl')):
            rej = (json.loads(line).get('adapter', {}).get('clock_sync') or {}).get('rejects', rej)
        bad = [e for e in events(out)[n_ev:] if e['event'] == 'clock_gate' and not e['ok']]
        d.check('forged_reports_rejected_by_hmac', rej.get('EDGE_HEALTH_AUTH_FAILED', 0) > 3, rej)
        d.check('forged_reports_do_not_affect_mission', fin.get('status') == 'SUCCEEDED' and not bad, (fin.get('status'), bad[:2]))
    finally:
        f.close()
