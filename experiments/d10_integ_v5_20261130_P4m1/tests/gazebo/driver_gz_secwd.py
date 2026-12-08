"""보안 + 분산 Watchdog 후보의 Gazebo 드라이버. map·nav는 기존 driver_gz 시나리오를 그대로 쓰되, 시작 전에 Watchdog 승인 상태를 기다린다.
fault: 저장 지도에서 이동 중 (1) LIMO 쪽 중계 종료 (2) Agent 종료를 주입 → 정지 → 복구 후 **새 승인 없이 움직이지 않음** →
새 승인·새 목표로만 다시 이동 → 이동 중 취소·정지. 모두 SIMULATION이며 실차 정지의 증거가 아니다."""
import json
import os
import sys
import time

import driver_gz as gz                           # noqa: E402  (argv: <OUT> <scenario>)
import rclpy

OUT, SCEN = gz.OUT, gz.SCEN


def wd_last(since=0.0):
    last = None
    try:
        for line in open(os.path.join(OUT, 'wd_status.csv')):
            t, js = line.rstrip('\n').split('\t', 1)
            if float(t) >= since:
                last = json.loads(js)
    except (OSError, ValueError):
        pass
    return last


def wd_states(since):
    out = []
    try:
        for line in open(os.path.join(OUT, 'wd_status.csv')):
            t, js = line.rstrip('\n').split('\t', 1)
            if float(t) >= since:
                d = json.loads(js)
                k = (d.get('state'), d.get('reason'))
                if not out or out[-1][1:] != k:
                    out.append((round(float(t) - since, 2),) + k)
    except (OSError, ValueError):
        pass
    return out[:8]


def ctl(kind, name):
    d = os.path.join(OUT, 'ctl' if kind == 'edge' else 'ctl_local')
    os.makedirs(d, exist_ok=True)
    open(os.path.join(d, '%s.%d.cmd' % (name, int(time.time() * 1000))), 'w').close()


def ready_to_rearm(d, label):
    """장애 뒤의 새 승인. 게이트의 HOLD(세션 만료)는 새 arm이 세션을 다시 여는 정상 복구 경로이므로 그 사유만 남았으면 승인을 **요청**한다.
    다른 차단(센서·위치추정·Safety 래치)이 있으면 요청하지 않는다. 래치된 Edge는 arm이 거부된다(강제 해제 없음)."""
    if d.gate['armed']:
        return True
    ok = d.until(lambda: not [b for b in d.gate['block_reasons'] if not (b.startswith('NOT_ARMED') or b.startswith('EDGE_NOT_READY:HOLD:'))]
                 and (wd_last(time.time() - 1.0) or {}).get('state') == 'MOTION_AUTHORIZED', 25)
    if not ok:
        return d.check(label + '_not_blocked', False, (d.gate['block_reasons'], wd_last(), d.gate_latches(0)))
    return d.arm(expect=False) or d.check(label + '_arm', False, (d.gate.get('last_reject'), d.gate['block_reasons']))


def start_moving(d, label):
    """새 승인 뒤 앞뒤 목표를 차례로 시도해 실제 이동(GT 0.08 m 이상)이 시작된 목표를 돌려준다."""
    if not ready_to_rearm(d, label):
        return None
    tried = []
    for dist in (1.2, 0.8, -0.8, 0.5, -0.5):
        if not d.gate['armed'] and not ready_to_rearm(d, label):
            return None
        x, y = d.goal_ahead(dist)
        t = time.time()
        rid = d.goal(x, y, yaw=d.gate['localization']['pose'][2])
        if d.until(lambda: d.travelled(t) > 0.08 or (d.results.get(rid) or [['']])[-1][0] in ('REJECTED', 'ABORTED', 'FAILED'), 20) and d.travelled(t) > 0.08:
            return rid
        tried.append((dist, d.results.get(rid)))
        d.operator(op='disarm')
        d.spin(2.0)
    d.check(label + '_moving', False, (tried, d.gate['block_reasons'], wd_last()))
    return None


def reset_results():
    try:
        return [json.loads(x) for x in open(os.path.join(OUT, 'local_reset.log')) if x.startswith('{')]
    except OSError:
        return []


def local_reset_if_latched(d, label):
    """Edge가 래치됐으면 LIMO 앞 운영자의 로컬 해제를 한 번 요청한다. 해제만으로는 움직이지 않아야 한다."""
    state = (d.gate.get('edge') or {}).get('state')
    if state != 'FAULT_LATCHED':
        d.check(label + '_edge_state_after_recovery', True, state)
        return
    n, t = len(reset_results()), time.time()
    ctl('edge', 'local_reset')
    d.until(lambda: len(reset_results()) > n, 30)
    r = reset_results()[n:]
    d.spin(6.0)
    d.check(label + '_latched_cleared_only_by_local_reset', bool(r) and r[-1].get('success') is True, (state, r, (d.gate.get('edge') or {}).get('state')))
    d.check(label + '_local_reset_alone_does_not_move', not d.nonzero(since=t) and d.travelled(t) < 0.02 and not d.gate['armed'],
            (len(d.nonzero(since=t)), round(d.travelled(t), 3), d.gate['armed']))


def fault(d, label, kind, kill, restart):
    rid = start_moving(d, label)
    if rid is None:
        return
    tf = time.time()
    ctl(kind, kill)
    d.spin(5.0)
    nz = d.nonzero(since=tf)
    last_ms = round((max(r[0] for r in nz) - tf) * 1000) if nz else 0
    d.check(label + '_final_output_stops', last_ms <= 800 and not d.nonzero(since=tf + 1.0),
            {'last_nonzero_ms': last_ms, 'wd': wd_states(tf), 'gt_travel_after_1s': round(d.travelled(tf + 1.0), 3)})
    d.check(label + '_gazebo_robot_stops', d.travelled(tf + 2.0) < 0.02, round(d.travelled(tf + 2.0), 3))
    tr = time.time()
    ctl(kind, restart)
    d.spin(12.0)
    d.check(label + '_no_motion_without_new_approval', not d.nonzero(since=tr) and d.travelled(tr) < 0.02,
            {'nonzero': len(d.nonzero(since=tr)), 'gt': round(d.travelled(tr), 3), 'armed': d.gate['armed'], 'wd': wd_states(tr),
             'outcome': (d.results.get(rid) or [None])[-1]})
    d.operator(op='disarm')
    d.spin(2.0)
    local_reset_if_latched(d, label)


def scen_fault(d):
    saved = json.load(open(os.path.join(OUT, 'saved_map.json')))
    if not gz.load_and_confirm(d, saved):
        return
    d.spin(5.0)
    fault(d, 'relay_kill', 'edge', 'relay_kill', 'relay_start')
    fault(d, 'agent_kill', 'local', 'agent_kill', 'agent_start')
    rid = start_moving(d, 'after_faults')
    d.check('moves_again_with_new_approval', rid is not None, wd_last())
    if rid is not None:
        tc = time.time()
        d.cancel_pub.publish(gz.base.String(data=json.dumps({'request_id': rid})))
        o = d.outcome(rid, timeout=15)
        d.spin(3.0)
        d.check('cancel_confirmed_and_stops', o == ('CANCELED', 'USER_CANCEL') and not d.nonzero(since=tc + 1.0)
                and d.travelled(tc + 1.5) < 0.02, (o, round(d.travelled(tc + 1.5), 3)))


def main():
    rclpy.init()
    d = gz.G()
    try:
        # map 단계만 시작 전에 전체 준비를 요구한다. nav·fault는 초기 자세·확인을 시나리오 안에서 하므로 여기서는 Watchdog 승인만 기다린다.
        ready = d.ready(120) if SCEN == 'map' else True
        authorized = ready and d.until(lambda: bool(d.gate) and (wd_last(time.time() - 1.0) or {}).get('state') == 'MOTION_AUTHORIZED', 120)
        d.check('watchdog_authorized_before_scenario', bool(authorized), wd_last())
        if authorized:
            # nav 단계는 새 Gazebo(로봇이 지도 원점)에서 시작하므로 기존 'loc' 시나리오(위치추정 → 전·후방 목표 → 이동 중 취소)를 쓴다.
            {'map': gz.scen_map, 'nav': gz.scen_loc, 'fault': scen_fault}[SCEN](d)
    except Exception as exc:
        import traceback
        traceback.print_exc()
        d.check('driver_completed', False, repr(exc))
    summary = {s: sum(c['status'] == s for c in d.checks) for s in ('PASS', 'FAIL')}
    json.dump({'scenario': SCEN, 'summary': summary, 'checks': d.checks, 'results': d.results},
              open(os.path.join(OUT, f'result_{SCEN}.json'), 'w'), ensure_ascii=False, indent=1)
    print('D5_GAZEBO_SECWD', SCEN, summary, flush=True)
    d.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if d.checks and not summary['FAIL'] else 1)


if __name__ == '__main__':
    main()
