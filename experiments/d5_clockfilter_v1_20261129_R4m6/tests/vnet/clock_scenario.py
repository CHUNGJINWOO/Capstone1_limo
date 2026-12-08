"""P0-3 통합 장애 시험(SCEN=clk_<장애>, 전체 체인: Fleet → Gate → central_net → Edge Gate → Watchdog → Safety Gate → Mock 바퀴).

순서: 주행 중 **비영 바퀴 출력 확인**(없으면 시험 불성립) → 장애 주입 → 감지(central_net의 시계 판정 전이·센서 차단 사건) →
안전 차단(Central 게이트 disarm) → 최종 바퀴 0 → 원인 제거 → 새 요청 없이 재개 없음 → 새 승인·새 임무도 거부(래치) → LIMO 로컬 reset 뒤에도 동일.
시각은 모두 이 PC의 벽시각[s](한 호스트). 한도[s]는 설계 주기에서 나온 시험 기준이며 **실차 허용 정지 시간으로 승인된 값이 아니다.**"""
import json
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


def events(out):
    try:
        return [json.loads(x) for x in open(os.path.join(out, 'net_status.jsonl.events'))]
    except (OSError, ValueError):
        return []


def run(d, out, fault):
    if fault == 'forged':
        return run_forged(d, out)
    inject, restore, limit, reasons, basis = FAULTS[fault]
    f, lease = replay_scenario.setup(d, out)
    try:
        mid, t0 = replay_scenario.start_mission(d, f, lease, 'clk')
        moving = len(d.nonzero(since=time.time() - 0.5))
        if not d.check('nonzero_output_before_fault', moving > 3, {'rows_last_0p5s': moving, 'mission': f.status(mid).get('status')}):
            return                                                    # 비영 출력 없이 시작한 장애 시험은 불성립
        n_ev = len(events(out))
        tf = time.time()
        d.ctl(inject)
        seen = {'disarm': None, 'gate_reason': None}
        end = tf + max(6.0, limit + 3.0)
        while time.time() < end:
            d.spin(0.02)
            g = d.gate or {}
            if seen['disarm'] is None and g and not g.get('armed'):
                seen['disarm'], seen['gate_reason'] = time.time(), (g.get('last_invalidation'), g.get('block_reasons'))
        new = events(out)[n_ev:]
        det = next((e for e in new if (e['event'] == 'clock_gate' and not e['ok']) or e['event'] == 'sensor_block'), None)
        det_ms = det and round((det['t_wall'] - tf) * 1000)
        d.check('detected_with_expected_reason', bool(det) and det['reason'].startswith(reasons) and det['t_wall'] - tf <= limit,
                {'detect_ms': det_ms, 'reason': det and det['reason'], 'limit_ms': int(limit * 1000), 'basis': basis,
                 'process_note': None if det else 'net event 없음'})
        after = d.nonzero(since=tf)
        last = max((t for t, _, _ in after), default=tf)
        stop_ok = bool(det) and last <= det['t_wall'] + STOP_AFTER_DETECT_S and last - tf <= limit + STOP_AFTER_DETECT_S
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
