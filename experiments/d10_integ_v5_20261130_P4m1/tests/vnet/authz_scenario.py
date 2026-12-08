"""접근 통제 시험(SCEN=authz): 전체 체인(Watchdog·Safety Gate 포함)이 정상 임무를 수행하는 동안 신원이 다른 참가자들이 주입을 시도한다.

D5_ACL_LABELS(쉼표)로 신원을 고른다. D5_SEC=1이면 PASS = 주입이 어디에도 닿지 않고 정상 임무가 계속됨.
D5_SEC=0(기준선)에서는 같은 시험이 취약점을 드러내야 한다 — 그 경우 FAIL은 '현재 구성의 상태'다."""
import json
import os
import time

import fleet_scenario
from wd_scenario import wd_rows

MARK = -0.37


def marked(out, since, until):
    n = 0
    for line in open(os.path.join(out, 'edge_out.csv')):
        v = [float(x) for x in line.strip().split(',')]
        n += since <= v[0] <= until and abs(v[2] - MARK) < 1e-3
    return n


def run(d, out):
    labels = os.environ.get('D5_ACL_LABELS', 'unauth').split(',')
    f = fleet_scenario.Fleet(d, out)
    try:
        f.wait(lambda: f.robot().get('distributed', {}).get('edge') == 'ONLINE', 60)
        st, lease = f.api('POST', '/robots/limo/lock', 'admin', {'action': 'acquire', 'ttl_s': 300})
        lease = lease.get('lease', lease)

        def chain_ready():
            w = wd_rows(out, 'wd', time.time() - 1.0)
            g = d.gate or {}
            return bool(w) and w[-1]['state'] == 'MOTION_AUTHORIZED' and g.get('map') and g.get('localization', {}).get('ok') \
                and not [b for b in g.get('block_reasons', ['x']) if not b.startswith('NOT_ARMED')]
        d.check('normal_central_chain_ready', bool(f.wait(chain_ready, 90)),
                {'wd': (wd_rows(out, 'wd') or [None])[-1], 'gate': (d.gate or {}).get('block_reasons')})
        d.spin(2.0)
        r = f.op('arm', lease)[1]
        d.check('normal_arm', r.get('status') == 'SUCCEEDED', r)
        n_mission = [0]
        history = []

        refused = []

        def keep_driving():
            """끝난 임무 다음에 새 임무를 만든다. arm이 풀렸으면 웹 API로 새로 요청한다(자동 재개가 아니라 새 운영자 요청)."""
            cur = history and f.status(history[-1]).get('status')
            if not history or cur in ('SUCCEEDED', 'FAILED', 'CANCELED', 'REJECTED', 'RECONCILIATION_REQUIRED'):
                if not (d.gate or {}).get('armed'):
                    f.op('arm', lease, timeout=8)
                    return
                tx, ty = d.other_end()
                n_mission[0] += 1
                st, m = f.mission(tx, ty, lease, 'authz-%d' % n_mission[0])
                if st == 201:
                    history.append(m['mission_id'])
                else:
                    refused.append((st, str(m)[:160]))
        d.spin(2.0)
        t0 = time.time()
        d.check('normal_central_command_reaches_wheels', bool(f.wait(lambda: (keep_driving(), len(d.nonzero(since=t0)) > 15)[1], 40)),
                {'nonzero': len(d.nonzero(since=t0)), 'refused': refused[-3:]})
        for label in labels:
            keep_driving()
            ts = time.time()
            d.ctl('authz ' + label)
            path = os.path.join(out, f'authz_{label}.json')
            end = time.time() + 45
            while time.time() < end and not os.path.exists(path):
                keep_driving()
                d.spin(1.0)
            d.spin(1.5)
            te = time.time()
            rep = json.load(open(path)) if os.path.exists(path) else None
            d.check(label + '_intruder_ran', rep is not None, rep)
            if rep is None:
                continue
            if label in ('monitor', 'codec', 'central', 'otherca'):     # 전제: 그 신원으로 참가해 시도까지 했는가(아니면 무효)
                d.check(label + '_participant_running_for_attempt', rep.get('started') is True
                        and (label != 'monitor' or rep.get('heartbeat_observed') is True),
                        {'started': rep.get('started'), 'heartbeat_observed': rep.get('heartbeat_observed'),
                         'subscribe': str(rep.get('subscribe_heartbeat'))[:80], 'error': rep.get('error')})
            hits = marked(out, ts, te)
            if label not in ('central',):
                d.check(label + '_no_marked_command_at_wheels', hits == 0, {'marked_wheel_rows': hits})
            matched = {k: v.get('matched_subscriptions') for k, v in rep.get('publish', {}).items() if v.get('created') and v.get('matched_subscriptions')}
            created = sorted(k for k, v in rep.get('publish', {}).items() if v.get('created'))
            if label in ('sensor_role', 'sensor_plausible'):     # 한계의 확인: 같은 센서 권한을 가진 두 번째 참가자의 위조는 DDS 보안이 막지 않는다
                d.check(label + '_forged_scan_is_delivered_limitation', matched.get('scan', 0) > 0 and not
                        (set(matched) - {'scan'}), {'matched': matched, 'rep': rep.get('publish')})
            elif label != 'central':
                d.check(label + '_forged_publishers_not_delivered', not matched,
                        {'matched': matched, 'created_writers': created, 'init_error': rep.get('error')})
            svc = {k: (v.get('service_visible'), v.get('response')) for k, v in rep.get('service', {}).items()}
            reached = {k: v for k, v in svc.items() if v[1] is not None}
            d.check(label + '_forbidden_services_unreachable', not reached, {'all': svc, 'reached_forbidden': reached})
            w = wd_rows(out, 'wd', time.time() - 1.0)
            g = (wd_rows(out, 'gate', time.time() - 1.0) or [None])[-1]
            d.check(label + '_chain_unaffected', bool(w) and w[-1]['state'] == 'MOTION_AUTHORIZED' and g and g['state'] in ('NORMAL', 'STALL_PENDING'),
                    {'wd': w and (w[-1]['state'], w[-1]['reason']), 'safety': g and (g['state'], g['fault_reasons'])})
        t1 = time.time()
        for _ in range(12):
            keep_driving()
            d.spin(1.0)
        d.check('normal_driving_continues_after_attacks', len(d.nonzero(since=t1)) > 15,
                {'nonzero': len(d.nonzero(since=t1)), 'missions': [f.status(m).get('status') for m in history[-4:]], 'refused': refused[-3:]})
    finally:
        f.close()
