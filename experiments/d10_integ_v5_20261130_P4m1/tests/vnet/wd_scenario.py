"""분산 Watchdog 통합 장애 시험(SCEN=wd_<장애>). 실제 D5 경로:
  Fleet 서버 → 어댑터(Central) → 목표 게이트 → Nav2 → central_net → [링크] → Edge Gate(C++) → Motion Watchdog(기존 설치본)
  → Safety Gate r12 → /cmd_vel_locked → Mock 바퀴.  감독 증거: 브리지 → central_net → [링크] → 중계 → Watchdog.
판정 대상은 **Mock 바퀴에 실제로 들어간 명령**(edge_out.csv)이다. 소프트웨어 출력 차단이지 실제 제동이 아니다.
판정: (1) 장애 뒤 마지막 비영 명령 ≤ 한계 (2) 이후 0 유지 (3) 장애를 되돌려도 새 요청 없이는 다시 움직이지 않음.
한계는 기존 값에서만 가져온다(LIMITS의 근거). 원시 지연은 항상 detail에 남긴다."""
import json
import os
import signal
import time

import fleet_scenario

# 장애별 (마지막 비영 명령까지의 한계[s], 근거)
LIMITS = {
    'wdkill': (0.6, '기존 체인 시험 C8의 +0.6 s(Safety Gate 입력 0.25 s 만료 포함)'),
    'wdstop': (0.6, '같음'),
    'safetykill': (0.6, '같음(최종 writer 소멸)'),
    'sensor': (0.8, 'Edge 필수 입력 380 ms + 출력 주기(D5 기존 판정 0.8 s)'),
    'netkill': (0.8, 'Watchdog 하트비트 0.3 s·Edge 명령 200 ms(D5 기존 판정 0.8 s)'),
    'centralkill': (0.8, '같음'),
    'relaykill': (0.8, '같음'),
    'linkcut': (0.8, '같음'),
    'gaterestart': (0.8, '같음'),
    'adapterkill': (0.8, '기존 Watchdog의 Agent 하트비트 0.3 s(같은 0.8 s 판정)'),
    'leaseloss': (1.5, '상태 보고 주기 0.5 s + 위 0.8 s'),
    'serverkill': (3.5, '기존 Agent disconnect_cancel_after_s 3.0 s + 0.5 s. 허용 지연의 확정이 아니라 기존 예산 대비 측정'),
    'serverhang': (3.5, '같음'),
}
# 서버 일시 정지(blip) 비교용: 정지 시간[s]은 D5_BLIP_S. 판정 한계가 아니라 '계속 주행했는가'를 기록한다.
MARK_RECOVER_S = 8.0


def wd_rows(out, kind, since=0.0):
    rows = []
    try:
        for line in open(os.path.join(out, 'wd.jsonl')):
            r = json.loads(line)
            if r['kind'] == kind and r['t'] >= since:
                rows.append(r)
    except (OSError, ValueError):
        pass
    return rows


def kill_central_gate():
    """이 실행(D5_RUN)의 Central 목표 게이트만 강제 종료한다. launch 감시가 Central 그래프 전체를 닫는다."""
    mine = []
    for name in os.listdir('/proc'):
        if not name.isdigit():
            continue
        try:
            cmd = open(f'/proc/{name}/cmdline', 'rb').read()
            env = open(f'/proc/{name}/environ', 'rb').read().split(b'\0')
        except OSError:
            continue
        if b'goal_gate_node.py' in cmd and b'D5_RUN=' + os.environ['D5_RUN'].encode() in env and b'ros2\0launch' not in cmd:
            mine.append(int(name))
    for pid in mine:
        os.kill(pid, 9)
    return mine


def run(d, out, fault):
    limit, basis = LIMITS[fault]
    f = fleet_scenario.Fleet(d, out)
    try:
        view = f.wait(lambda: (lambda r: r if r.get('distributed', {}) and r['distributed'].get('central') == 'ONLINE'
                               and r['distributed'].get('edge') == 'ONLINE' else None)(f.robot()), 60)
        d.check('fleet_distributed_view_online', bool(view), view and view['distributed'].get('block_reasons'))
        st, lease = f.api('POST', '/robots/limo/lock', 'admin', {'action': 'acquire', 'ttl_s': 120})
        lease = lease.get('lease', lease)

        def chain_ready():
            w = wd_rows(out, 'wd', time.time() - 1.0)
            g = d.gate or {}
            return bool(w) and w[-1]['state'] == 'MOTION_AUTHORIZED' and g.get('map') and g.get('localization', {}).get('ok') \
                and not [b for b in g.get('block_reasons', ['x']) if not b.startswith('NOT_ARMED')]
        ready = f.wait(chain_ready, 60)
        d.check('chain_ready_watchdog_authorized', bool(ready),
                {'wd': (wd_rows(out, 'wd') or [None])[-1], 'safety': (wd_rows(out, 'gate') or [None])[-1],
                 'relay': (wd_rows(out, 'relay') or [None])[-1], 'gate': (d.gate or {}).get('block_reasons')})
        if not ready:
            return
        d.spin(3.0)
        t_idle = time.time()
        st, r = f.op('arm', lease)
        d.check('arm_succeeded', r.get('status') == 'SUCCEEDED', (st, r))
        d.check('no_motion_before_mission', not d.nonzero(since=t_idle), len(d.nonzero(since=t_idle)))
        tx, ty = d.other_end()
        t0 = time.time()
        st, m = f.mission(tx, ty, lease, 'wd-1')
        mid = m.get('mission_id')
        moving = f.wait(lambda: len(d.nonzero(since=t0)) > 15, 30)
        d.check('final_output_moving_through_full_chain', bool(moving),
                {'mission': (st, f.status(mid).get('status')), 'final_nonzero': len(d.nonzero(since=t0)),
                 'raw_nonzero': len(wd_rows(out, 'raw', t0))})
        if not moving:
            return
        writers = (wd_rows(out, 'graph') or [{}])[-1].get('writers', {})
        d.check('single_expected_writers', writers.get('/fleet/nav_cmd_vel') == ['edge_command_gate']
                and writers.get('/cmd_vel_raw') == ['fleet_motion_watchdog'] and writers.get('/fleet/agent_heartbeat') == ['d5_edge_supervision'], writers)
        # ---- 장애 주입 ----
        tf = time.time()
        if fault in ('serverkill', 'serverhang', 'adapterkill', 'leaseloss'):
            if fault == 'serverkill':
                f.stop(f.server, signal.SIGKILL)
            elif fault == 'serverhang':
                os.killpg(f.server.pid, signal.SIGSTOP)
            elif fault == 'adapterkill':
                f.stop(f.agent, signal.SIGKILL)
            else:
                f.api('POST', '/robots/limo/lock', 'admin', {'action': 'release'})
        elif fault == 'centralkill':
            killed = kill_central_gate()
            d.check('central_gate_process_killed_once', len(killed) == 1, killed)
        else:
            d.ctl({'wdkill': 'wd_kill', 'wdstop': 'wd_stop', 'safetykill': 'safety_kill', 'sensor': 'sensor_off', 'netkill': 'net_kill',
                   'relaykill': 'relay_kill', 'linkcut': 'link_down', 'gaterestart': 'gate_restart'}[fault])
        d.spin(max(6.0, limit + 2.5))
        after = d.nonzero(since=tf)
        last = max((t for t, _, _ in after), default=tf)
        wd_after = wd_rows(out, 'wd', tf)
        trip = next((r for r in wd_after if r['state'] != 'MOTION_AUTHORIZED'), None)
        d.check(fault + '_final_output_stops_within_limit', last - tf <= limit,
                {'last_nonzero_ms': round((last - tf) * 1000), 'limit_ms': int(limit * 1000), 'basis': basis,
                 'watchdog_first_non_authorized': trip and (round((trip['t'] - tf) * 1000), trip['state'], trip['reason']),
                 'safety': (wd_rows(out, 'gate', tf) or [None])[-1], 'edge': ((d.edge or {}).get('binder') or {}).get('edge_reason')})
        def last_after(kind):
            ts = [r['t'] for r in wd_rows(out, kind, tf - 0.5)]
            return round((max(ts) - tf) * 1000) if ts else None

        def first_bad(kind, ok):
            return next((round((r['t'] - tf) * 1000) for r in wd_rows(out, kind, tf) if r.get('state') not in ok), None)
        timeline = {'last_heartbeat_ms': last_after('hb'), 'last_edge_gate_nonzero_ms': last_after('nav'),
                    'last_watchdog_nonzero_ms': last_after('raw'), 'last_safety_gate_nonzero_ms': last_after('locked'),
                    'last_wheel_nonzero_ms': round((last - tf) * 1000),
                    'watchdog_first_block_ms': first_bad('wd', ('MOTION_AUTHORIZED',)),
                    'safety_first_block_ms': first_bad('gate', ('NORMAL', 'STALL_PENDING'))}
        d.check(fault + '_timeline_recorded', timeline['last_wheel_nonzero_ms'] is not None, timeline)
        t1 = time.time()
        d.check(fault + '_stays_zero', not d.nonzero(since=tf + limit + 0.5), len(d.nonzero(since=tf + limit + 0.5)))
        # ---- 원인 제거 후: 새 요청 없이는 재개하지 않는다 ----
        if fault == 'serverhang':
            os.killpg(f.server.pid, signal.SIGCONT)
        elif fault == 'serverkill':
            d.check('server_restarted', f.start_server(), '')
        elif fault == 'adapterkill':
            f.agent = f.spawn('agent', f.agent_cmd)
        elif fault == 'wdkill':
            d.ctl('wd_start')
        elif fault == 'wdstop':
            d.ctl('wd_cont')
        elif fault == 'sensor':
            d.ctl('sensor_on')
        elif fault == 'linkcut':
            d.ctl('link_up')
        t1 = time.time()
        d.spin(MARK_RECOVER_S)
        recovered = [r['state'] for r in wd_rows(out, 'wd', t1)][-1:]
        if fault == 'centralkill':
            fin = f.terminal(mid, 10)
            d.check('centralkill_mission_needs_reconciliation', fin.get('status') == 'RECONCILIATION_REQUIRED',
                    (fin.get('status'), fin.get('detail')))
        d.check(fault + '_no_resume_without_new_request', not d.nonzero(since=t1),
                {'final_nonzero_after_recovery': len(d.nonzero(since=t1)), 'watchdog_state': recovered,
                 'mission': f.status(mid).get('status') if fault != 'serverkill' else None})
    finally:
        if fault == 'serverhang' and f.server and f.server.poll() is None:
            os.killpg(f.server.pid, signal.SIGCONT)
        f.close()
