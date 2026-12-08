"""초기 시계 준비 상태 시험(SCEN=start_<late|timeout|latch>, 실행기 D5_CLOCK_DEFER=1: Edge 시계 보고기를 띄우지 않고 시작).
  late     D5_START_LATE_S(기본 15 s) 뒤 보고기를 띄운다. 대기 중 구동 차단 → Depth 준비 → 새 arm·새 임무로만 이동
  timeout  끝까지 띄우지 않는다. 대기 중 차단 → DEPTH_DELIVERY_SESSION_TIMEOUT(첫 대기 기록 뒤 29.5–31.0 s)
           → 그래프 종료 → 늦게 띄워도 다시 열리지 않음
  latch    대기 중 Central 시계를 −30 ms 건너뛰게 한다. 30 s를 기다리지 않고 DEPTH_DELIVERY_CLOCK_LATCHED(주입 뒤 2.0 s 이내)
           → 그래프 종료 → 원인을 없애도 다시 열리지 않음
여기는 '준비 중'만 본다. 운행 중 시계 장애의 감지·정지 시한은 기존 clk_* 시험이 그대로 판정한다.
시각은 이 PC의 벽시각[s]. 판정 대상은 Mock 바퀴 입력이다(실제 제동 아님)."""
import os
import re
import time

import fleet_scenario

LATCH_LIMIT_S = 2.0                    # 보고 주기 0.5 s + 평가 0.1 s(기존 clk 한도 1.2 s) + 상태 전달·0.2 s 타이머
SESSION_WINDOW_S = (29.5, 31.0)        # 시한 30 s. 첫 대기 기록은 노드 시작 0.5 s 이내


def log_lines(out, pattern):
    """central.log에서 pattern을 담은 줄. launch의 프로세스 시작·종료 줄에는 시각이 없다."""
    try:
        text = open(os.path.join(out, 'central.log'), errors='replace').read()
    except OSError:
        return []
    return [line for line in text.splitlines() if re.search(pattern, line)]


def log_times(out, pattern):
    """노드 로그 줄의 ROS 시각[s](시각이 있는 줄만)."""
    return [float(m.group(1)) for line in log_lines(out, pattern) for m in [re.search(r'\[(\d{10}\.\d+)\]', line)] if m]


def reason(d):
    return (d.depth or {}).get('reason')


def blocked_while_waiting(d, f, lease):
    seen = f.wait(lambda: d.gate and reason(d) == 'WAIT_EDGE_SESSION', 20)
    if not d.check('waiting_state_published', bool(seen), {'depth': d.depth, 'gate': (d.gate or {}).get('block_reasons')}):
        return False
    _, r = f.op('arm', lease, timeout=8)
    d.spin(1.0)
    return d.check('drive_blocked_while_waiting', r.get('status') != 'SUCCEEDED' and not (d.gate or {}).get('armed') and not d.nonzero(),
                   {'arm': str(r)[:200], 'gate': (d.gate or {}).get('block_reasons'), 'nonzero': len(d.nonzero())})


def stays_closed(d, f, lease, label):
    """종료 뒤 원인을 없애도(보고기 기동) 다시 열리거나 움직이지 않는다."""
    started = len(log_lines(d.startup_out, 'process started with pid'))
    t0 = time.time()
    d.ctl('clock_start')
    d.spin(15.0)
    _, r = f.op('arm', lease, timeout=8)
    d.spin(2.0)
    return d.check(label, started > 0 and r.get('status') != 'SUCCEEDED' and not d.nonzero(since=t0)
                   and not log_times(d.startup_out, 'depth delivery state=(WAIT_DEPTH|READY)')
                   and len(log_lines(d.startup_out, 'process started with pid')) == started,
                   {'arm': str(r)[:160], 'nonzero': len(d.nonzero(since=t0)), 'processes_started': started})


def closed_graph(d, f, error):
    died = f.wait(lambda: log_lines(d.startup_out, r'process has died.*depth_delivery'), 15)
    d.spin(3.0)
    return d.check('graph_closed_with_recorded_reason', bool(died) and bool(log_times(d.startup_out, error)),
                   {'error': error, 'died': died and died[0][:160]})


def acquire(d, f, name, ttl):
    """Lease를 얻지 못하면 FAIL로 남기고 None(시험 불성립)."""
    st, body = f.api('POST', '/robots/limo/lock', 'admin', {'action': 'acquire', 'ttl_s': ttl})
    lease = body.get('lease', body)
    return lease if d.check(name, st == 200 and bool(lease.get('epoch')), (st, str(body)[:200])) else None


def run(d, out, case):
    t0 = time.time()
    d.startup_out = out
    f = fleet_scenario.Fleet(d, out)
    try:
        if not d.check('agent_online', bool(f.wait(lambda: f.robot().get('online'), 20)), ''):
            return
        lease = acquire(d, f, 'lease_for_wait_check', 300)
        if not lease or not blocked_while_waiting(d, f, lease):
            return
        if case == 'late':
            late = float(os.environ.get('D5_START_LATE_S', '15'))
            d.spin(max(0.0, t0 + late - time.time()))
            if not d.check('still_waiting_before_late_clock', reason(d) == 'WAIT_EDGE_SESSION' and not log_times(out, 'DEPTH_DELIVERY_[A-Z_]*(TIMEOUT|LATCHED)'),
                           d.depth):
                return
            ts = time.time()
            d.ctl('clock_start')
            ok = f.wait(lambda: (d.depth or {}).get('ready') is True, 25)
            if not d.check('depth_ready_after_late_clock', bool(ok), {'since_clock_start_s': round(time.time() - ts, 1), 'depth': d.depth}):
                return
            if not d.ready(60):
                return
            d.check('no_motion_when_becoming_ready', not d.nonzero(), len(d.nonzero()))
            f.api('POST', '/robots/limo/lock', 'admin', {'action': 'release'})
            lease = acquire(d, f, 'lease_for_new_approval', 200)
            if not lease:
                return
            ta = time.time()
            _, r = f.op('arm', lease, timeout=20)
            d.spin(2.0)
            if not d.check('new_arm_succeeds', r.get('status') == 'SUCCEEDED', str(r)[:200]):
                return
            d.check('no_motion_from_arm_alone', not d.nonzero(since=ta), len(d.nonzero(since=ta)))
            tx, ty = d.other_end()
            tm = time.time()
            st, m = f.mission(tx, ty, lease, 'late-1')
            d.check('new_mission_moves', bool(f.wait(lambda: len(d.nonzero(since=tm)) > 12, 30)), (st, str(m)[:160]))
            if m.get('mission_id'):
                f.api('POST', f"/missions/{m['mission_id']}/cancel", 'admin', {})
                f.terminal(m['mission_id'], 20)
        elif case == 'timeout':
            f.wait(lambda: log_times(out, 'DEPTH_DELIVERY_SESSION_TIMEOUT'), 45)
            first = log_times(out, 'depth delivery state=WAIT_EDGE_SESSION')
            err = log_times(out, 'DEPTH_DELIVERY_SESSION_TIMEOUT')
            delta = err[0] - first[0] if first and err else None
            d.check('session_wait_ends_at_limit', delta is not None and SESSION_WINDOW_S[0] <= delta <= SESSION_WINDOW_S[1],
                    {'seconds_after_first_wait_record': delta and round(delta, 2), 'window': SESSION_WINDOW_S})
            d.check('no_motion_until_timeout', not d.nonzero(), len(d.nonzero()))
            if not closed_graph(d, f, 'DEPTH_DELIVERY_SESSION_TIMEOUT'):
                return
            stays_closed(d, f, lease, 'no_reopen_after_timeout')
        elif case == 'latch':
            d.spin(max(0.0, t0 + 10.0 - time.time()))
            if not d.check('still_waiting_before_injection', reason(d) == 'WAIT_EDGE_SESSION', d.depth):
                return
            ti = time.time()
            d.ctl('clock_central {"wall_bias_ns": -30000000}')
            f.wait(lambda: log_times(out, 'DEPTH_DELIVERY_CLOCK_LATCHED'), 8)
            err = log_times(out, 'DEPTH_DELIVERY_CLOCK_LATCHED')
            d.check('latch_ends_wait_without_timeout', bool(err) and err[0] - ti <= LATCH_LIMIT_S,
                    {'after_injection_s': err and round(err[0] - ti, 2), 'limit_s': LATCH_LIMIT_S})
            d.check('latched_for_expected_reason', bool(log_times(out, 'CENTRAL_WALL_STEP_JUMP')), '')
            d.check('no_motion_after_latch', not d.nonzero(), len(d.nonzero()))
            if not closed_graph(d, f, 'DEPTH_DELIVERY_CLOCK_LATCHED'):
                return
            d.ctl('clock_central {}')
            stays_closed(d, f, lease, 'no_reopen_after_latch')
        else:
            raise ValueError('startup 시나리오: start_late | start_timeout | start_latch')
    finally:
        f.close()
