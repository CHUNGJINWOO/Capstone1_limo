"""P0-3 통합 장애 시험(SCEN=clk_<장애>, 전체 체인: Fleet → Gate → central_net → Edge Gate → Watchdog → Safety Gate → Mock 바퀴).

순서: 주행 중 **비영 바퀴 출력 확인**(없으면 시험 불성립) → 장애 주입 → 감지(central_net의 시계 판정 전이·센서 차단 사건) →
안전 차단(Central 게이트 disarm) → 최종 바퀴 0 → 원인 제거 → 새 요청 없이 재개 없음 → 새 승인·새 임무도 거부(래치) → LIMO 로컬 reset 뒤에도 동일.
시각은 모두 이 PC의 벽시각[s](한 호스트). 한도[s]는 설계 주기에서 나온 시험 기준이며 **실차 허용 정지 시간으로 승인된 값이 아니다.**"""
import json
import math
import os
import time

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
# 마지막 비영 바퀴의 절대 한도[s, tf 기준]. 지정이 없으면 기존 식(감지 한도 + 0.6 s). 완화하는 값은 넣지 않는다.
WHEEL_LIMIT_S = {'ikill': 0.8, 'ieof': 0.8, 'istop': 2.2, **{'f_' + k: 0.8 for k in FRAME_FAULTS}}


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


def check_unverified_never_accepted(d, out, fault, new):
    """상태가 고정되지 않은 응답자의 프로브 응답이 감시기에 **한 번도** 수락되지 않았는가. 기록이 없으면 FAIL(근거 없음)."""
    if fault == 'rogue':
        sent = reply_times(os.path.join(out, 'clock_rogue.log'), 'clock_rogue: REPLY ')
    else:
        sent = reply_times(os.path.join(out, 'clock_second.log'), 'edge_clock: TRACE ', 'probe_reply')
    traced = [e for e in new if e['event'] == 'trace_probe_rx']
    accepted = {e.get('t2_mono_ns') for e in events(out) if e['event'] == 'trace_probe_rx' and e.get('accepted')}
    traced_any = any(e['event'] == 'trace_probe_rx' for e in events(out))
    d.check('unverified_responder_never_accepted', bool(sent) and traced_any and not (sent & accepted),
            {'sent': len(sent), 'seen_after_inject': len(traced), 'accepted_overlap': len(sent & accepted), 'trace': traced_any})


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
    d.check('no_motion_during_inspection', not d.nonzero(since=0), len(d.nonzero(since=0)))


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
    inject, restore, limit, reasons, basis = FAULTS[fault]
    f, lease = replay_scenario.setup(d, out)
    try:
        mid, t0 = replay_scenario.start_mission(d, f, lease, 'clk')
        moving = len(d.nonzero(since=time.time() - 0.5))
        if not d.check('nonzero_output_before_fault', moving > 3, {'rows_last_0p5s': moving, 'mission': f.status(mid).get('status')}):
            return                                                    # 비영 출력 없이 시작한 장애 시험은 불성립
        if fault == 'second' and os.environ.get('D5_PHASE_MS'):
            wait_for_phase(d, out)
            moving = len(d.nonzero(since=time.time() - 0.5))          # 기다린 뒤에도 주행 중이어야 장애 시험이 성립한다
            if moving <= 3:
                d.check('nonzero_output_before_fault', False, {'after_phase_wait_rows': moving})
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
        after = d.nonzero(since=tf)
        last = max((t for t, _, _ in after), default=tf)
        stop_ok = (bool(det) and last <= det['t_wall'] + STOP_AFTER_DETECT_S
                   and last - tf <= WHEEL_LIMIT_S.get(fault, limit + STOP_AFTER_DETECT_S))
        d.check('final_wheel_zero_after_detection', stop_ok,
                {'last_nonzero_ms': round((last - tf) * 1000), 'after_detect_ms': det and round((last - det['t_wall']) * 1000)})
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
        d.check('no_resume_after_cause_removed', not d.nonzero(since=tr) and not (d.gate or {}).get('armed'),
                {'nonzero': len(d.nonzero(since=tr)), 'gate': (d.gate or {}).get('block_reasons'), 'mission': f.status(mid).get('status')})
        # ---- 새 승인·새 임무: 래치돼 거부돼야 한다 ----
        tn = time.time()
        st_arm, r = f.op('arm', lease, timeout=14)
        tx, ty = d.other_end()
        st_m, m = f.mission(tx, ty, lease, 'after-fault')
        d.spin(6.0)
        d.check('new_arm_rejected_until_central_restart', r.get('status') != 'SUCCEEDED' and not (d.gate or {}).get('armed') and not d.nonzero(since=tn),
                {'arm': (st_arm, r.get('status'), str(r.get('detail'))[:120]), 'mission': (st_m, str(m)[:100]), 'nonzero': len(d.nonzero(since=tn))})
        # ---- LIMO 로컬 reset 뒤에도 Central 래치는 남는다 ----
        tl = time.time()
        d.ctl('local_reset')
        d.spin(5.0)
        st_arm, r = f.op('arm', lease, timeout=14)
        d.spin(4.0)
        d.check('local_reset_does_not_clear_central_latch', r.get('status') != 'SUCCEEDED' and not d.nonzero(since=tl),
                {'arm': (r.get('status'), str(r.get('detail'))[:120]), 'nonzero': len(d.nonzero(since=tl))})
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
