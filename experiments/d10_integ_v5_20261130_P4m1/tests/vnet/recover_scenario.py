"""SCEN=recover: 시계 장애 래치 → 원인 제거 → **Central 두 프로세스·그래프 재시작** → 새 승인으로만 재주행(전체 체인, Mock 바퀴).

확인: (1) 장애 주입 전 비영 출력 (2) 재시작 전에는 원인을 지워도 재개 없음 (3) 재시작 뒤 새 요청 없이 이동 없음·arm 아님·이전 임무가
진행 중이 아님 (4) 이전 Lease로 arm 없이 낸 임무가 바퀴를 움직이지 않음 (5) 새 Lease 뒤 이전 Lease 값 거부 (6) 새 Lease·새 arm·새 임무로만
이동. 시간은 이 PC의 벽시각. 재시작은 시험 실행기가 수행한다(local_side.sh의 재시작 + run_vnet.sh의 net_restart).
Fleet 서버는 재시작하지 않는다(= 웹 쪽 상태가 남아 있는 불리한 조건)."""
import json
import os
import time

import clock_scenario
import replay_scenario

ACTIVE = ('QUEUED', 'DISPATCHED', 'RUNNING', 'ACTIVE', 'ACCEPTED', 'PENDING')


def run(d, out):
    f, lease = replay_scenario.setup(d, out)
    times = {}
    try:
        mid, _ = replay_scenario.start_mission(d, f, lease, 'recover')
        d.spin(0.1)
        rows, why = clock_scenario.wheel(out)
        ok_before, info = clock_scenario.clock_evidence.before_evidence(rows, time.time() - 0.05)
        if not d.check('nonzero_output_before_fault', ok_before, {**info, 'record': why}):
            return
        old_central = d.gate['central_session']
        audit = os.environ.get('D5_RECOVER_AUDIT') == '1'            # 4C: 재시작 전후의 통로 보유자·inode·시간 이름공간
        if audit:
            clock_scenario.check_audit(d, out, 'fd_audit', 'fd_audit_before_restart')
        tf = time.time()
        # 4C: 수신부 장애 뒤의 재시작을 같은 흐름으로 본다(D5_RECOVER_FAULT=ingest_kill). 지정하지 않으면 기존의 시계 점프.
        d.ctl(os.environ.get('D5_RECOVER_FAULT') or 'clock_edge {"wall_bias_ns": 30000000}')
        d.spin(5.0)
        after = d.nonzero(since=tf)
        times['fault_to_last_wheel_nonzero_ms'] = round((max((t for t, _, _ in after), default=tf) - tf) * 1000)
        clock_scenario.check_quiet(d, out, 'blocked_after_fault', tf + 1.8, bool(d.gate) and not d.gate.get('armed'),
                                   {**times, 'gate': (d.gate or {}).get('block_reasons')})
        d.ctl('clock_edge {}')
        d.spin(5.0)
        st_arm, r = f.op('arm', lease, timeout=14)
        d.spin(3.0)
        clock_scenario.check_quiet(d, out, 'cause_removed_does_not_recover_without_restart', tf + 1.8, clock_scenario.refused(r),
                                   {'arm': r.get('status'), 'gate': (d.gate or {}).get('block_reasons')})
        # ---- Central 재시작 ----
        tr = time.time()
        open(os.path.join(out, 'restart_central'), 'w').close()
        ok = d.until(lambda: os.path.exists(os.path.join(out, 'central_restarted')), 40)
        d.check('central_graph_relaunched', ok, None)
        d.ctl('net_restart')

        def new_ready():
            g = d.gate or {}
            return bool(g) and g.get('central_session') not in (None, old_central) and g.get('map') and g.get('localization', {}).get('ok') \
                and not [b for b in g.get('block_reasons', ['x']) if not b.startswith('NOT_ARMED')]
        got = d.until(new_ready, 120)
        times['restart_to_new_graph_ready_s'] = got and round(time.time() - tr, 1)
        if not d.check('new_central_session_ready', got, {**times, 'gate': (d.gate or {}).get('block_reasons')}):
            return
        d.spin(12.0)
        if audit:
            clock_scenario.check_audit(d, out, 'fd_audit_after', 'fd_audit_after_restart')
        old = f.status(mid)
        clock_scenario.check_quiet(d, out, 'no_motion_without_new_approval', tr)
        d.check('new_central_not_armed', not d.gate.get('armed'), d.gate.get('block_reasons'))
        d.check('old_mission_not_active', old.get('status') not in ACTIVE, old.get('status'))
        tx, ty = d.other_end()
        t_old = time.time()
        st_m, m = f.mission(tx, ty, lease, 'old-lease-no-arm')
        d.spin(8.0)
        clock_scenario.check_quiet(d, out, 'old_lease_mission_without_arm_does_not_move', t_old, True,
                                   {'http': st_m, 'mission': str(m)[:200],
                                    'later': m.get('mission_id') and f.status(m['mission_id']).get('status')})
        if m.get('mission_id'):                                      # 접수만 되고 남은 임무가 새 arm 뒤에 실행되지 않는지 아래에서 본다
            f.api('POST', f"/missions/{m['mission_id']}/cancel", 'admin', {})
        # ---- 새 승인 ----
        f.api('POST', '/robots/limo/lock', 'admin', {'action': 'release'})
        st, fresh = f.api('POST', '/robots/limo/lock', 'admin', {'action': 'acquire', 'ttl_s': 200})
        fresh = fresh.get('lease', fresh)
        d.check('new_lease_has_new_epoch', fresh.get('epoch') not in (None, lease['epoch']), {'old': lease['epoch'], 'new': fresh.get('epoch')})
        st_o, ro = f.op('arm', lease, timeout=14)
        st_om, om = f.mission(tx, ty, lease, 'old-lease-after-new')
        d.spin(4.0)
        clock_scenario.check_quiet(d, out, 'old_lease_rejected_after_new_lease', t_old, clock_scenario.refused(ro) and st_om >= 400,
                                   {'arm': (st_o, ro.get('status'), str(ro.get('detail'))[:100]), 'mission_http': st_om})
        ta = time.time()
        st_a, ra = f.op('arm', fresh, timeout=20)
        if ra.get('status') != 'SUCCEEDED':                          # LIMO 로컬 래치가 있으면 로컬 운영자 reset 뒤 다시 승인
            times['arm_before_local_reset'] = (ra.get('status'), str(ra.get('detail'))[:100])
            d.ctl('local_reset')
            d.spin(6.0)
            st_a, ra = f.op('arm', fresh, timeout=20)
        d.spin(1.0)
        clock_scenario.check_quiet(d, out, 'no_motion_from_arm_alone', ta, True, {'arm': ra.get('status'), **times})
        times['restart_to_armed_s'] = round(time.time() - tr, 1) if ra.get('status') == 'SUCCEEDED' else None
        if not d.check('new_arm_succeeds', ra.get('status') == 'SUCCEEDED', {'arm': ra, **times}):
            return
        t_new = time.time()
        tx, ty = d.other_end()
        st_n, n = f.mission(tx, ty, fresh, 'new-mission')
        moved = f.wait(lambda: len(d.nonzero(since=t_new)) > 12, 30)
        times['restart_to_driving_s'] = moved and round(min(t for t, _, _ in d.nonzero(since=t_new)) - tr, 1)
        d.check('new_mission_moves', bool(moved), {'http': st_n, **times})
        fin = f.terminal(n.get('mission_id'), 40) if n.get('mission_id') else {}
        d.check('new_mission_succeeds', fin.get('status') == 'SUCCEEDED', fin.get('status'))
        json.dump(times, open(os.path.join(out, 'recover_times.json'), 'w'), indent=1)
    finally:
        f.close()
