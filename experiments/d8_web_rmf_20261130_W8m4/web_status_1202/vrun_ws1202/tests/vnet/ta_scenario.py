"""SCEN=ta | ta_blip: T-A(시계 '증명 실패' → 닫음 → 운영자 재승인) 가상망 격리 시험.
전체 체인: Fleet → 게이트 → central_net → 실제 C++ Edge Gate → Watchdog → Safety Gate → Mock 바퀴. 합성 chrony, 지연은 실제 netem.

ta      : ① 주행 중 왕복 지연(편도 40 ms) → 닫힘·바퀴 0·Edge 비래치 → 지연 제거 → 10 s 뒤 열림 → 자동 재개 없음 → 새 arm·새 임무
          ② 맵핑 중 같은 장애 → PAUSED → 자동 RESUME 없음 → 새 arm → RESUME → PAUSE → SAVE
          ③ 닫혀 있는 동안 동기 이상(Edge UNSYNCED) → 영구 래치, 원인 제거 뒤에도 거부
ta_blip : 링크 4 s 단절. Central 쪽은 비래치 복귀와 SLAM 유지를 확인하고, LIMO 쪽(기존 동작: 명령 끊김 래치)은 관측으로 남긴다.
판정에 쓰는 시간은 이 PC의 벽시각(한 호스트). 한도는 설계 확인용이며 실차 허용 정지 시간이 아니다. 실차·실제 chrony 미검증.
"""
import json
import os
import time

from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

import clock_scenario
import replay_scenario
import web_view_recorder

ACTIVE = ('QUEUED', 'DISPATCHED', 'RUNNING', 'ACTIVE', 'ACCEPTED', 'PENDING')
HOLD_S = float(os.environ.get('D5_CLOCK_REPROVE') or 0)
d_out = ['']                                   # check_quiet에 넘길 실행 폴더


def sync(d):
    return (((d.edge or {}).get('adapter') or {}).get('clock_sync') or {})


def binder(d):
    return (d.edge or {}).get('binder') or {}


def events(out, kind=None, since=0.0):
    rows = []
    try:
        for line in open(os.path.join(out, 'net_status.jsonl.events')):
            try:
                e = json.loads(line)
            except ValueError:
                continue
            if (kind is None or e.get('event') == kind) and e.get('t_wall', 0) >= since:
                rows.append(e)
    except OSError:
        pass
    return rows


class Scans:
    """central_local이 Central 그래프에 내보낸 스캔(= 센서 관문을 통과한 것)의 (수신 벽시각, stamp)."""

    def __init__(self, d):
        self.rows = []
        d.create_subscription(LaserScan, '/d3/edge/scan', lambda m: self.rows.append(
            (time.time(), m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)), qos_profile_sensor_data)

    def between(self, a, b):
        return [r for r in self.rows if a <= r[0] <= b]


def cut_and_reopen(d, out, scans, tag, closed_for=6.0):
    """지연 주입 → 닫힘 확인 → 지연 제거 → 열림까지. 반환 정보(실패하면 None)."""
    info = {'before': {'fault_epoch': binder(d).get('edge_fault_epoch'), 'session': binder(d).get('session_id'),
                       'central_session': d.gate.get('central_session'), 'edge': d.gate.get('edge'),
                       'epoch': ((d.edge or {}).get('adapter') or {}).get('epoch'), 'cuts': sync(d).get('cuts')}}
    t1 = time.time()
    d.ctl('netem delay 40ms')
    closed = d.until(lambda: sync(d).get('ok') is False, 8)
    cut = [e for e in events(out, 'clock_gate', t1) if e.get('ok') is False]
    info['closed'] = {'after_s': round(cut[0]['t_wall'] - t1, 2) if cut else None, 'reason': cut[0].get('reason') if cut else None,
                      'net_latched': sync(d).get('net_latched'), 'reproving': sync(d).get('reproving')}
    if not d.check(tag + '_closed_without_latch', bool(closed and cut) and sync(d).get('net_latched') is None
                   and bool(sync(d).get('reproving')), info['closed']):
        return None
    t_cut = cut[0]['t_wall']
    d.spin(1.5)
    clock_scenario.check_quiet(d, out, tag + '_wheels_zero_within_1s_of_cut', t_cut + 1.0, True, {})
    d.check(tag + '_gate_disarmed', d.gate.get('armed') is False and (d.edge.get('clock_gate') or {}).get('ok') is False
            and (d.edge.get('clock_gate') or {}).get('latched') is False, {'armed': d.gate.get('armed'), 'gate': d.edge.get('clock_gate')})
    b = binder(d)
    d.check(tag + '_edge_session_alive_not_latched', b.get('binder_state') == 'STANDBY' and not b.get('active_authorization_id')
            and b.get('edge_fault_epoch') == info['before']['fault_epoch'],
            {k: b.get(k) for k in ('binder_state', 'binder_reason', 'edge_state', 'edge_fault_epoch', 'active_authorization_id')})
    d.spin(closed_for)
    d.check(tag + '_stays_closed_while_delayed', sync(d).get('ok') is False and sync(d).get('net_latched') is None, sync(d).get('reason'))
    t2 = time.time()
    d.ctl('netem delay 0ms')
    opened = d.until(lambda: sync(d).get('ok') is True and (d.edge.get('clock_gate') or {}).get('ok') is True, HOLD_S + 25)
    ok_ev = [e for e in events(out, 'clock_gate', t2) if e.get('ok') is True]
    t_open = ok_ev[0]['t_wall'] if ok_ev else None
    info['reopen'] = {'after_restore_s': None if t_open is None else round(t_open - t2, 2), 'latched': sync(d).get('net_latched')}
    if not d.check(tag + '_reopens_after_continuous_ok', bool(opened) and t_open is not None and t_open - t2 >= HOLD_S, info['reopen']):
        return None
    rp = events(out, 'clock_reproved', t2)
    info['new_epoch'] = [{k: e.get(k) for k in ('cuts', 'epoch', 'since_ns')} for e in rp]
    d.check(tag + '_new_sensor_epoch_once', len(rp) == 1 and rp[0]['epoch'] == info['before']['epoch'] + 1, info['new_epoch'])
    d.spin(6.0)
    leaked = scans.between(t_cut + 0.3, t_open - 0.05)
    d.check(tag + '_no_scan_accepted_while_closed', not leaked, {'count': len(leaked), 'window_s': round(t_open - t_cut, 1)})
    after = scans.between(t_open, time.time())
    since = rp[0]['since_ns'] * 1e-9 if rp else 0
    old = [r for r in after if r[1] < since]
    d.check(tag + '_scans_resume_none_older_than_new_epoch', len(after) > 10 and not old, {'after': len(after), 'older': len(old)})
    d.check(tag + '_map_published_after_reopen', any(t > t_open + 1.0 for t in d.map_times), len(d.map_times))
    d.check(tag + '_central_session_kept_continuity_advanced', d.gate.get('central_session') == info['before']['central_session']
            and (d.gate.get('edge') or {}).get('epoch') != (info['before']['edge'] or {}).get('epoch'),
            {'before': info['before']['edge'], 'after': d.gate.get('edge')})
    info.update(t1=t1, t_cut=t_cut, t2=t2, t_open=t_open)
    return info


def ready(d):
    g = d.gate or {}
    return bool(g.get('map')) and (g.get('localization') or {}).get('ok') \
        and not [x for x in g.get('block_reasons', ['x']) if not x.startswith('NOT_ARMED')]


def run(d, out):
    scans = Scans(d)
    d_out[:] = [out]
    f, lease = replay_scenario.setup(d, out)
    web_view_recorder.start(f, out)        # [Claude-04] 관찰만(데몬 스레드, 시나리오와 함께 끝남)
    info = {'hold_s': HOLD_S}
    try:
        d.check('reprove_enabled', HOLD_S > 0 and sync(d).get('cuts') == 0, {'hold': HOLD_S, 'cuts': sync(d).get('cuts')})
        if os.environ.get('D5_WHEEL_STATIONARY') == '1':       # 양성 대조: 게이트가 실제로 바퀴 odom 전달 토픽을 구독하고 값이 흐른다
            got = []
            d.create_subscription(Odometry, '/d5/edge/wheel_odom', lambda m: got.append(1), qos_profile_sensor_data)
            d.spin(3.0)
            subs = [i.node_name for i in d.get_subscriptions_info_by_topic('/d5/edge/wheel_odom')]
            gate_other = [i.node_name for i in d.get_subscriptions_info_by_topic('/odom_nav2') if 'gate' in i.node_name]
            d.check('wheel_odom_is_gate_stationary_source', len(got) > 10 and any('gate' in n for n in subs) and not gate_other,
                    {'messages': len(got), 'subscribers': subs, 'gate_on_lidar_odom': gate_other})
        # ① 주행 중
        mid, _ = replay_scenario.start_mission(d, f, lease, 'ta1')
        d.spin(0.2)
        c = cut_and_reopen(d, out, scans, 'drive')
        info['drive'] = c
        if c is None:
            return
        d.spin(10.0)
        clock_scenario.check_quiet(d, out, 'drive_no_auto_resume_after_reopen', c['t_cut'] + 1.0, d.gate.get('armed') is False
                                   and not binder(d).get('active_authorization_id'), {'gate': d.gate.get('block_reasons')})
        old = f.status(mid).get('status')
        d.check('drive_old_mission_not_active', old not in ACTIVE, old)
        d.check('drive_ready_again_only_not_armed', bool(d.until(lambda: ready(d), 30)), d.gate.get('block_reasons'))
        ta = time.time()
        _, ra = f.op('arm', lease, timeout=20)
        d.spin(2.0)
        clock_scenario.check_quiet(d, out, 'drive_no_motion_from_arm_alone', ta, True, {'arm': ra.get('status')})
        if not d.check('drive_new_arm_succeeds_without_edge_reset', ra.get('status') == 'SUCCEEDED', str(ra)[:200]):
            return
        t_new = time.time()
        tx, ty = d.other_end()
        _, n = f.mission(tx, ty, lease, 'ta-new')
        d.check('drive_new_mission_moves', bool(f.wait(lambda: len(d.nonzero(since=t_new)) > 12, 30)), str(n)[:160])
        fin = f.terminal(n.get('mission_id'), 40) if n.get('mission_id') else {}
        d.check('drive_new_mission_succeeds', fin.get('status') == 'SUCCEEDED', fin.get('status'))
        d.spin(2.0)
        # ② 맵핑 중
        if not d.gate.get('armed'):
            f.op('arm', lease, timeout=20)
        _, rm = f.op('mapping_start', lease, timeout=20)
        running = d.until(lambda: d.gate.get('mapping') == 'RUNNING', 10)
        if not d.check('mapping_running_before_fault', bool(running), (str(rm)[:160], d.gate.get('mapping'))):
            return
        c = cut_and_reopen(d, out, scans, 'mapping')
        info['mapping'] = c
        if c is None:
            return
        paused = d.until(lambda: d.gate.get('mapping') == 'PAUSED', 20)
        d.check('mapping_paused_confirmed_after_reopen', bool(paused), d.gate.get('mapping'))
        d.spin(10.0)
        d.check('mapping_no_auto_resume', d.gate.get('mapping') == 'PAUSED' and d.gate.get('armed') is False,
                (d.gate.get('mapping'), d.gate.get('armed')))
        _, r0 = f.op('mapping_resume', lease, timeout=20)
        d.spin(1.0)
        d.check('mapping_resume_refused_without_new_arm', r0.get('status') != 'SUCCEEDED' and d.gate.get('mapping') == 'PAUSED',
                (str(r0)[:160], d.gate.get('mapping')))
        d.until(lambda: ready(d), 30)
        _, ra = f.op('arm', lease, timeout=20)
        _, r1 = f.op('mapping_resume', lease, timeout=20)
        d.check('mapping_resumes_after_new_arm', ra.get('status') == 'SUCCEEDED' and bool(d.until(lambda: d.gate.get('mapping') == 'RUNNING', 10)),
                (ra.get('status'), r1.get('status'), d.gate.get('mapping')))
        f.op('mapping_pause', lease, timeout=20)
        d.until(lambda: d.gate.get('mapping') == 'PAUSED', 20)
        # Fleet.op의 첫 인자 이름이 name이라 저장 이름은 API 본문으로 직접 보낸다.
        st, rs = f.api('POST', '/robots/limo/distributed-op', 'admin', {'op': 'save', 'lease_epoch': lease['epoch'], 'name': 'ta_after_reprove'})
        if st == 202:
            cid = rs['command_id']
            rs = f.wait(lambda: (lambda c: c if c.get('status') in ('SUCCEEDED', 'FAILED', 'REJECTED', 'EXPIRED') else None)(
                f.api('GET', f'/robots/limo/distributed-op/{cid}', 'admin')[1]), 60) or {'status': 'TIMEOUT'}
        info['save'] = {k: rs.get(k) for k in ('status', 'detail')}
        d.check('map_save_after_two_interruptions', rs.get('status') == 'SUCCEEDED', str(info['save'])[:300])
        d.check('two_interruptions_counted', sync(d).get('cuts') == 2, sync(d).get('cuts'))
        if os.environ.get('D5_TA_B1') == '1':
            lease = b1_during_cut(d, f, lease)
            if lease is None:
                return
        # ③ 닫혀 있는 동안 동기 이상 → 영구 래치
        t3 = time.time()
        d.ctl('netem delay 40ms')
        d.until(lambda: sync(d).get('ok') is False, 8)
        d.ctl('clock_edge {"leap": "Not synchronised"}')
        latched = d.until(lambda: sync(d).get('net_latched'), 8)
        info['anomaly'] = {'latched': sync(d).get('net_latched'), 'after_s': round(time.time() - t3, 2)}
        d.check('anomaly_during_interruption_latches', bool(latched), info['anomaly'])
        d.ctl('clock_edge {}')
        d.ctl('netem delay 0ms')
        d.spin(HOLD_S + 8.0)
        d.check('anomaly_latch_survives_restore', sync(d).get('ok') is False and bool(sync(d).get('net_latched'))
                and (d.edge.get('clock_gate') or {}).get('latched') is True, d.edge.get('clock_gate'))
        _, ra = f.op('arm', lease, timeout=20)
        d.spin(2.0)
        clock_scenario.check_quiet(d, out, 'anomaly_arm_refused_no_motion', t3 + 3.0, ra.get('status') != 'SUCCEEDED'
                                   and d.gate.get('armed') is False, {'arm': str(ra)[:160]})
    finally:
        info['final'] = {'sync': {k: sync(d).get(k) for k in ('ok', 'reason', 'net_latched', 'cuts')}}
        json.dump(info, open(os.path.join(out, 'ta_info.json'), 'w'), ensure_ascii=False, indent=1, default=str)
        f.close()


def kinds(f, after):
    st, body = f.api('GET', '/events?limit=500', 'admin')
    return [e['kind'] for e in (body.get('events', []) if st == 200 else []) if e['id'] > after]


def b1_during_cut(d, f, lease):
    """B1(Lease 상실 정지)과 T-A의 접점: 시계가 닫힌 동안 제어권을 해제한다. 다시 열려 정지가 확인되면 폐기가 확인되고,
    자동으로 아무것도 켜지지 않으며 새 제어권 → arm → RESUME으로만 이어진다. 새 제어권을 돌려주고, 실패하면 None."""
    if not d.gate.get('armed'):
        f.op('arm', lease, timeout=20)
    f.op('mapping_resume', lease, timeout=20)
    if not d.check('b1_mapping_running_before_cut', bool(d.until(lambda: d.gate.get('mapping') == 'RUNNING', 10)), d.gate.get('mapping')):
        return None
    st, body = f.api('GET', '/events?limit=500', 'admin')
    last = max((e['id'] for e in body.get('events', [])), default=0)
    d.ctl('netem delay 40ms')
    d.check('b1_cut_closed', bool(d.until(lambda: sync(d).get('ok') is False, 8)) and sync(d).get('net_latched') is None, sync(d).get('reason'))
    t0 = time.time()
    f.api('POST', '/robots/limo/lock', 'admin', {'action': 'release'})
    d.check('b1_revoked_on_release_during_cut', bool(f.wait(lambda: 'drive_authority_revoked' in kinds(f, last), 8)), kinds(f, last)[-6:])
    d.spin(3.0)
    d.ctl('netem delay 0ms')
    d.check('b1_clock_reopens', bool(d.until(lambda: sync(d).get('ok') is True, HOLD_S + 25)) and sync(d).get('net_latched') is None,
            sync(d).get('reason'))
    d.check('b1_revoke_confirmed_after_reopen', bool(f.wait(lambda: 'drive_authority_revoke_confirmed' in kinds(f, last), 40)),
            {'events': kinds(f, last)[-8:], 'mapping': d.gate.get('mapping')})
    d.spin(5.0)
    clock_scenario.check_quiet(d, d_out[0], 'b1_no_motion_no_auto_resume', t0 + 1.0, d.gate.get('armed') is False
                               and d.gate.get('mapping') != 'RUNNING', {'mapping': d.gate.get('mapping')})
    _, lease2 = f.api('POST', '/robots/limo/lock', 'admin', {'action': 'acquire', 'ttl_s': 300})
    lease2 = lease2.get('lease', lease2)
    d.until(lambda: ready(d), 30)
    _, ra = f.op('arm', lease2, timeout=20)
    _, rr = f.op('mapping_resume', lease2, timeout=20)
    ok = ra.get('status') == 'SUCCEEDED' and bool(d.until(lambda: d.gate.get('mapping') == 'RUNNING', 10))
    d.check('b1_new_lease_arm_resume', ok, (str(ra)[:160], str(rr)[:160], d.gate.get('mapping')))
    f.op('mapping_pause', lease2, timeout=20)
    d.until(lambda: d.gate.get('mapping') == 'PAUSED', 20)
    return lease2 if ok else None


def run_blip(d, out):
    scans = Scans(d)
    f, lease = replay_scenario.setup(d, out)
    web_view_recorder.start(f, out)        # [Claude-04] 관찰만(데몬 스레드, 시나리오와 함께 끝남)
    info = {'hold_s': HOLD_S}
    try:
        mid, _ = replay_scenario.start_mission(d, f, lease, 'tablip')
        d.spin(0.2)
        before = {'central_session': d.gate.get('central_session'), 'fault_epoch': binder(d).get('edge_fault_epoch')}
        t1 = time.time()
        d.ctl('link_down')
        d.spin(4.0)
        t2 = time.time()
        d.ctl('link_up')
        clock_scenario.check_quiet(d, out, 'blip_wheels_zero_within_1s', t1 + 1.0, True, {})
        opened = d.until(lambda: sync(d).get('ok') is True, HOLD_S + 30)
        info['clock'] = {'reopened': bool(opened), 'after_up_s': round(time.time() - t2, 1), 'latched': sync(d).get('net_latched'),
                         'cuts': sync(d).get('cuts')}
        d.check('blip_central_clock_reopens_without_latch', bool(opened) and sync(d).get('net_latched') is None, info['clock'])
        d.spin(10.0)
        t_end = time.time()
        d.check('blip_scans_resume_and_map_published', len(scans.between(t_end - 5.0, t_end)) > 10
                and any(t > t2 + 2.0 for t in d.map_times), (len(scans.between(t_end - 5.0, t_end)), len(d.map_times)))
        d.check('blip_central_session_kept', d.gate.get('central_session') == before['central_session'], before)
        clock_scenario.check_quiet(d, out, 'blip_no_motion_without_new_approval', t1 + 1.0, d.gate.get('armed') is False,
                                   {'gate': d.gate.get('block_reasons')})
        d.check('blip_old_mission_not_active', f.status(mid).get('status') not in ACTIVE, f.status(mid).get('status'))
        # 관측: LIMO 쪽 상태(기존 동작). 합격/불합격이 아니라 현장 절차(로컬 reset 필요 여부)의 근거.
        info['edge_after_blip'] = {k: binder(d).get(k) for k in ('binder_state', 'binder_reason', 'edge_state', 'edge_fault_epoch')}
        info['gate_blocks'] = d.gate.get('block_reasons')
        print('OBSERVED edge_after_blip', info['edge_after_blip'], info['gate_blocks'], flush=True)
    finally:
        json.dump(info, open(os.path.join(out, 'ta_blip_info.json'), 'w'), ensure_ascii=False, indent=1, default=str)
        f.close()
