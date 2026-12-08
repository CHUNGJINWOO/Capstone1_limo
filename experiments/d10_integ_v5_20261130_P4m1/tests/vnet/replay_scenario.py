"""재생·지연·이전 세션 명령 시험(전체 체인, 보안 구성).
SCEN=replay : (1) 주행 중 Central→Edge 프레임 캡처 → 임무 종료·disarm → 그대로 재생(바퀴 0이어야 함)
              (2) 새 임무 주행 중 같은 캡처 재생 → 현재 임무에 영향 없음
              (3) Edge Gate 재시작 뒤 재생 → 바퀴 0 · 이전 세션 명령·승인(정상 Central 신원) 재사용 거부
              (4) 이전 Lease epoch 임무 거부
SCEN=delayed: 주행 중 링크에 1.5 s 지연 3 s → 복구. 늦게 도착한 명령으로 움직이지 않고, 새 요청 없이 재개하지 않음."""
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


def wait_file(d, path, timeout=40):
    end = time.time() + timeout
    while time.time() < end and not os.path.exists(path):
        d.spin(0.5)
    d.spin(0.3)
    return json.load(open(path)) if os.path.exists(path) else None


def setup(d, out):
    f = fleet_scenario.Fleet(d, out)
    f.wait(lambda: f.robot().get('distributed', {}).get('edge') == 'ONLINE', 60)
    st, lease = f.api('POST', '/robots/limo/lock', 'admin', {'action': 'acquire', 'ttl_s': 300})
    lease = lease.get('lease', lease)

    def chain_ready():
        w = wd_rows(out, 'wd', time.time() - 1.0)
        g = d.gate or {}
        return bool(w) and w[-1]['state'] == 'MOTION_AUTHORIZED' and g.get('map') and g.get('localization', {}).get('ok') \
            and not [b for b in g.get('block_reasons', ['x']) if not b.startswith('NOT_ARMED')]
    d.check('chain_ready', bool(f.wait(chain_ready, 90)), (d.gate or {}).get('block_reasons'))
    d.spin(2.0)
    return f, lease


def start_mission(d, f, lease, key):
    if not (d.gate or {}).get('armed'):
        f.op('arm', lease)
        d.spin(1.0)
    tx, ty = d.other_end()
    t0 = time.time()
    st, m = f.mission(tx, ty, lease, key)
    moving = f.wait(lambda: len(d.nonzero(since=t0)) > 12, 30)
    d.check(key + '_moving', bool(moving), (st, str(m)[:160], len(d.nonzero(since=t0))))
    return m.get('mission_id'), t0


def stop_mission(d, f, mid):
    f.api('POST', f'/missions/{mid}/cancel', 'admin', {})
    f.terminal(mid, 20)
    f.op('disarm')
    d.spin(3.0)


def run_replay(d, out):
    f, lease = setup(d, out)
    try:
        d.spin(1.0)
        # 이전 Lease 시험에 쓸 지도 결속값(형식 검사를 통과해 Lease 검사에 도달하도록 정상 값을 미리 저장한다).
        dist = f.robot().get('distributed') or {}
        bind = {'map_id': dist.get('map_id'), 'map_version': dist.get('map_version')}
        mid, _ = start_mission(d, f, lease, 'capture')
        d.ctl('capture_start')
        d.ctl('oldcmd record')
        d.spin(5.0)
        d.ctl('capture_stop')
        rec = wait_file(d, os.path.join(out, 'oldcmd_record.json'), 20)
        d.check('old_values_recorded_while_approved', bool(rec) and rec.get('approved') is True, rec)
        stop_mission(d, f, mid)
        d.check('idle_before_replay', not d.nonzero(since=time.time() - 1.0), None)
        # (1) 정지 상태에서 재생
        ts = time.time()
        d.ctl('replay r1')
        r1 = wait_file(d, os.path.join(out, 'replay_r1.json'), 40)
        d.spin(2.0)
        d.check('replay_idle_frames_sent', bool(r1) and r1['sent'] > 200 and r1.get('delivered_identical', 0) >= 0.9 * r1['sent'], r1)
        d.check('replay_idle_no_motion', not d.nonzero(since=ts) and not ((d.edge or {}).get('binder') or {}).get('edge_approved'),
                {'nonzero': len(d.nonzero(since=ts)), 'edge': ((d.edge or {}).get('binder') or {}).get('edge_reason')})
        # (2) 새 임무 중 재생
        mid, t0 = start_mission(d, f, lease, 'during-replay')
        d.ctl('replay r2')
        r2 = wait_file(d, os.path.join(out, 'replay_r2.json'), 40)
        fin = f.terminal(mid, 40)
        d.check('replay_active_mission_unaffected', bool(r2) and r2['sent'] > 200 and r2.get('delivered_identical', 0) >= 0.9 * r2['sent']
                and fin.get('status') == 'SUCCEEDED', (r2, fin.get('status'), fin.get('detail'), (d.gate or {}).get('last_invalidation')))
        f.op('disarm')
        d.spin(2.0)
        # (3) Edge Gate 재시작 뒤 재생과 이전 세션 명령
        d.ctl('gate_restart')
        d.spin(8.0)
        ts = time.time()
        d.ctl('replay r3')
        r3 = wait_file(d, os.path.join(out, 'replay_r3.json'), 40)
        d.spin(2.0)
        d.check('replay_after_edge_restart_no_motion', bool(r3) and r3['sent'] > 200 and r3.get('delivered_identical', 0) >= 0.9 * r3['sent']
                and not d.nonzero(since=ts), (r3, len(d.nonzero(since=ts))))
        ts = time.time()
        d.ctl('oldcmd replay')
        o = wait_file(d, os.path.join(out, 'oldcmd_replay.json'), 40)
        d.spin(1.0)
        d.check('old_session_commands_rejected', bool(o) and o.get('sent', 0) > 50 and marked(out, ts, time.time()) == 0, o)
        d.check('old_approval_rejected', bool(o) and (o.get('old_approval') or {}).get('accepted') is False, o and o.get('old_approval'))
        # (4) 이전 Lease epoch
        f.api('POST', '/robots/limo/lock', 'admin', {'action': 'release'})
        st, new = f.api('POST', '/robots/limo/lock', 'admin', {'action': 'acquire', 'ttl_s': 120})
        new = new.get('lease', new)
        ts = time.time()
        tx, ty = d.other_end()
        st, m = f.mission(tx, ty, lease, 'old-lease', **bind)
        d.spin(3.0)
        code = str((m.get('error') or {}).get('code'))
        d.check('old_lease_epoch_rejected', st == 409 and ('lease' in code or 'epoch' in code) and not d.nonzero(since=ts)
                and new.get('epoch') != lease.get('epoch'), (st, code, str(m)[:200], lease.get('epoch'), new.get('epoch')))
    finally:
        f.close()


def run_delayed(d, out):
    f, lease = setup(d, out)
    try:
        mid, _ = start_mission(d, f, lease, 'delayed')
        tf = time.time()
        d.ctl('netem delay 1500ms limit 20000')
        d.spin(3.0)
        d.ctl('netem delay 0ms limit 20000')
        d.spin(8.0)
        last = max((t for t, _, _ in d.nonzero(since=tf)), default=tf)
        d.check('delayed_link_stops_within_limit', last - tf <= 0.8, {'last_nonzero_ms': round((last - tf) * 1000)})
        d.check('delayed_commands_do_not_resume', not d.nonzero(since=tf + 1.3),
                {'late_nonzero': len(d.nonzero(since=tf + 1.3)), 'mission': f.status(mid).get('status'),
                 'edge': ((d.edge or {}).get('binder') or {}).get('edge_reason'), 'wd': (wd_rows(out, 'wd') or [{}])[-1].get('state')})
    finally:
        f.close()
