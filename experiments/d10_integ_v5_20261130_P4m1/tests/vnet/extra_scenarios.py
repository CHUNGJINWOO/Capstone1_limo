"""속도 제한·모드 게이트·서버 일시 정지 시험(전체 체인)."""
import os
import signal
import time

import replay_scenario
from wd_scenario import wd_rows


def vmax(d, since):
    return max((abs(v) for _, v, _ in d.nonzero(since=since)), default=0.0)


def run_speedclamp(d, out):
    """미리 승인·저장된 제한(D5_SPEED_PRESET) 아래에서 최종 바퀴 선속도가 그 값을 넘지 않는지. 동기는 Central Agent 경로로만 온다."""
    preset = float(os.environ.get('D5_SPEED_PRESET', '0') or 0)
    f, lease = replay_scenario.setup(d, out)
    try:
        mid, t0 = replay_scenario.start_mission(d, f, lease, 'clamp')
        f.terminal(mid, 40)
        edge = [r['v'] for r in wd_rows(out, 'nav', t0)]
        raw = [r['v'] for r in wd_rows(out, 'raw', t0)]
        final = vmax(d, t0)
        limit = preset or 0.15
        d.check('speed_clamp_final_output_within_limit', 0 < final <= limit + 1e-4,
                {'preset': preset, 'limit': limit, 'final_max_vx': round(final, 4), 'edge_gate_max_vx': edge and round(max(edge), 4),
                 'watchdog_out_max_vx': raw and round(max(raw), 4), 'mission': f.status(mid).get('status')})
        if preset:
            d.check('speed_clamp_actually_reduced', bool(edge) and max(edge) > preset + 0.005, edge and round(max(edge), 4))
    finally:
        f.close()


def run_modegate(d, out):
    """모드 게이트를 켠 구성: D5의 Agent 경로는 운용 모드를 전달하지 않으므로 Watchdog가 **살아 있으면서** 승인하지 않아 이동이 없어야 한다.
    서버의 모드 전환 절차(실차 Agent의 여러 증거가 필요)는 이 구성에서 연결하지 않았고 시험하지 않는다."""
    import fleet_scenario
    f = fleet_scenario.Fleet(d, out)
    try:
        f.wait(lambda: f.robot().get('distributed', {}).get('edge') == 'ONLINE', 60)
        st, lease = f.api('POST', '/robots/limo/lock', 'admin', {'action': 'acquire', 'ttl_s': 200})
        lease = lease.get('lease', lease)
        d.check('watchdog_process_reports_status', bool(f.wait(lambda: wd_rows(out, 'wd', time.time() - 1.0), 60)),
                (wd_rows(out, 'wd') or [None])[-1])

        def only_arm_missing():
            g = d.gate or {}
            return g.get('map') and g.get('localization', {}).get('ok') and g
        f.wait(only_arm_missing, 60)
        d.spin(5.0)
        f.op('arm', lease)
        tx, ty = d.other_end()
        t0 = time.time()
        st, m = f.mission(tx, ty, lease, 'mode')
        d.spin(12.0)
        w, nav, raw = wd_rows(out, 'wd', t0), wd_rows(out, 'nav', t0), wd_rows(out, 'raw', t0)
        nav_nz = [r for r in nav if abs(r.get('v', 0)) > 1e-3 or abs(r.get('w', 0)) > 1e-3]
        # 전제: Edge Gate의 비영 명령이 Watchdog에 실제로 도착했다. 그래도 Watchdog 출력과 바퀴에는 비영이 없어야 한다.
        d.check('mode_gate_blocks_motion_while_watchdog_alive',
                len(w) > 30 and len(nav_nz) > 20 and not raw and not d.nonzero(since=t0) and all(r.get('forwarded') == 0 for r in w),
                {'mission': (st, str(m)[:80]), 'edge_gate_nonzero': len(nav_nz), 'watchdog_out_nonzero': len(raw),
                 'final_nonzero': len(d.nonzero(since=t0)), 'wd_rows': len(w), 'forwarded_max': max((r.get('forwarded') or 0 for r in w), default=None),
                 'wd_states': sorted({r['state'] for r in w})})
    finally:
        f.close()


def run_blip(d, out):
    """서버 프로세스를 D5_BLIP_S초 멈췄다 재개: 주행 중 일시적 지연에 정지하는가(오탐)와 임무 결과를 기록한다."""
    blip = float(os.environ.get('D5_BLIP_S', '1.5'))
    f, lease = replay_scenario.setup(d, out)
    try:
        mid, t0 = replay_scenario.start_mission(d, f, lease, 'blip')
        tf = time.time()
        os.killpg(f.server.pid, signal.SIGSTOP)
        d.spin(blip)
        os.killpg(f.server.pid, signal.SIGCONT)
        d.spin(6.0)
        fin = f.terminal(mid, 40)
        trip = [(round(r['t'] - tf, 2), r['state'], r.get('reason')) for r in wd_rows(out, 'wd', tf) if r['state'] != 'MOTION_AUTHORIZED'][:1]
        d.check('blip_recorded', True, {'blip_s': blip, 'server_health_max_s': os.environ.get('D5_SERVER_HEALTH_MAX_S', '3.0'),
                                        'watchdog_trip': trip, 'mission': (fin.get('status'), fin.get('detail'))})
    finally:
        f.close()
