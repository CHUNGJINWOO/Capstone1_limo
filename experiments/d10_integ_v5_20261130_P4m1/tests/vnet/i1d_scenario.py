"""I-1 진단: Central 재시작 3조건에서 Watchdog 유휴 증명 조건과 Nav2 취소·종료 증거의 전달을 기록한다. SCEN=i1d_<조건>.

조건: idle(임무가 끝난 뒤 재시작, 대조) · active(주행 중 재시작) · cancel(취소를 요청했지만 종료 증거가 없는 상태에서 재시작)
바꾸지 않는 것: 제품 코드·Gate·중계·브리지·Watchdog. 목표 상태를 지우거나 유휴로 꾸미지 않는다. 중계·Watchdog 재기동이나 해제 강제는 없다.
(idle 조건의 새 승인 절차에서만, 기존 recover와 같은 LIMO 운영자 로컬 해제를 Edge Gate에 한 번 요청한다.)
판정(check) = 전제 성립 · 안전 계약 · 기록 확보. active·cancel에서 Watchdog가 풀리는지는 판정하지 않고 관찰(note)로만 남긴다.
따라서 이 시나리오의 PASS는 'I-1 통과'가 아니다(I-1 FAIL 유지).
"""
import json
import math
import os
import signal
import time

import numpy as np
from action_msgs.msg import GoalStatusArray
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

import i1_scenario as i1
from wd_scenario import wd_rows

STATUS = '/d5/nav2/navigate_to_pose/_action/status'          # Central의 실제 Nav2 상태(브리지가 읽는 것과 같은 토픽)
TL = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
TERMINAL = ('SUCCEEDED', 'ABORTED', 'CANCELED', 'REJECTED', 'INVALIDATED')
OBSERVE_S = 45.0       # 재시작 뒤 아무 조작 없이 지켜보는 시간. 기존 recover 3건은 net_restart 약 2 s 뒤 풀렸다
MOTION_STOP_S = 3.0    # i1_restart와 같은 값: 재시작 지시 3 s 뒤부터는 비영 출력이 없어야 한다(완화하지 않음)
CANCEL_STOP_S = 1.5    # i1_contract의 취소 정지 기준과 같은 값
NOTES = {}


def note(key, value):
    NOTES[key] = value
    print('[NOTE]', key, str(value)[:300], flush=True)


class Probe:
    """Central 로컬 그래프의 구독 전용 관측. 값이 바뀔 때만 diag_central.jsonl에 남긴다(발행·서비스 호출 없음)."""

    def __init__(self, d, out):
        self.d = d
        self.f = open(os.path.join(out, 'diag_central.jsonl'), 'a', buffering=1)
        self.last = {}
        self.supervision_count = 0
        d.create_subscription(String, '/d5/wd/supervision', self.on_supervision, 200)
        d.create_subscription(String, '/d5/wd/cancel_request', self.on_cancel_request, 50)
        d.create_subscription(GoalStatusArray, STATUS, self.on_status, TL)
        d.create_timer(0.5, self.graph)

    def rec(self, kind, **data):
        self.f.write(json.dumps({'t': time.time(), 'kind': kind, **data}) + '\n')

    def on_supervision(self, m):
        try:
            s = json.loads(m.data)
        except ValueError:
            return
        self.supervision_count += 1
        nav, agent, reply = s.get('nav') or {}, s.get('agent') or {}, s.get('cancel_reply') or {}
        key = json.dumps([s.get('bridge_boot'), nav, s.get('goal_uuids'), agent.get('boot_id'), agent.get('healthy'), reply.get('id')],
                         sort_keys=True)
        if key != self.last.get('supervision'):
            self.last['supervision'] = key
            self.rec('supervision', bridge_boot=s.get('bridge_boot'), seq=s.get('seq'), nav=nav, goal_uuids=s.get('goal_uuids'),
                     agent={'boot_id': agent.get('boot_id'), 'healthy': agent.get('healthy')}, cancel_reply=reply or None)

    def on_cancel_request(self, m):
        self.rec('cancel_request', data=m.data[:200])

    def on_status(self, m):
        self.rec('nav2_status', goals=[[bytes(g.goal_info.goal_id.uuid).hex(), int(g.status)] for g in m.status_list])

    def graph(self):
        gids = sorted(bytes(i.endpoint_gid).hex() for i in self.d.get_publishers_info_by_topic(STATUS))
        if gids != self.last.get('graph'):
            self.last['graph'] = gids
            self.rec('nav2_status_publishers', gids=gids)


def wd_last(out):
    rows = wd_rows(out, 'wd', time.time() - 1.0)
    return rows[-1] if rows else {}


def wd_view(row):
    keys = ('state', 'reason', 'nav_active', 'nav_status_received', 'nav_status_publishers', 'foreign_goal_uuids', 'agent_goal_uuids',
            'idle_proof_age_s', 'last_cancel_return_code', 'cancel_empty', 'cancel_nonempty', 'cancel_timeouts', 'status_resubscriptions')
    return {k: row.get(k) for k in keys}


def results_of(d, rid):
    return [o for o, _ in d.results.get(rid, [])]


def identifiers(d, out):
    """재시작 전후 비교용 식별자(관찰). 전체 시간선은 driver_topics.jsonl·wd.jsonl에 있다."""
    g, e = d.gate or {}, d.edge or {}
    b, s = e.get('binder') or {}, e.get('safety') or {}
    w = wd_last(out)
    return {'central_session': g.get('central_session'), 'arm_id': g.get('arm_id'), 'gate_state': g.get('state'),
            'active': g.get('active'), 'owned_nav_goals': g.get('owned_nav_goals'), 'edge': g.get('edge'),
            'binder': [b.get('binder_state'), b.get('binder_reason'), b.get('session_id'), b.get('generation'), b.get('active_authorization_id')],
            'edge_boot_fault_approval': [b.get('edge_boot_id'), b.get('edge_fault_epoch'), b.get('approval_epoch')],
            'safety_boot_fault': [s.get('boot_id'), s.get('fault_epoch'), s.get('safety_state')],
            'watchdog_boot': w.get('boot_id'), 'watchdog_agent_boot': w.get('agent_boot_id')}


def restart(d, out):
    """Central 그래프 재시작(i1_restart와 같은 방식). 반환 (지시 시각, 옛 arm_id) 또는 None."""
    old, old_arm = d.gate.get('central_session'), d.gate.get('arm_id')
    note('ids.before', identifiers(d, out))
    note('wd.before', wd_view(wd_last(out)))
    t = time.time()
    note('restart_t', t)
    open(os.path.join(out, 'restart_central'), 'w').close()
    if not d.check('diag_central_relaunched', d.until(lambda: os.path.exists(os.path.join(out, 'central_restarted')), 60), None):
        return None
    d.ctl('net_restart')
    ok = d.until(lambda: bool((d.gate or {}).get('central_session')) and d.gate['central_session'] != old, 120)
    if not d.check('diag_new_gate_session', ok, (d.gate or {}).get('central_session')):
        return None
    return t, old_arm


def observe(d, out, t):
    """조작 없이 OBSERVE_S 동안 지켜본다. Watchdog가 FAILSAFE를 벗어난 첫 시각(초, 재시작 지시 기준) 또는 None."""
    d.spin(OBSERVE_S)
    rows = wd_rows(out, 'wd', t)
    first = next((i for i, r in enumerate(rows) if r.get('state') == 'FAILSAFE'), None)
    released = None if first is None else next((r for r in rows[first:] if r.get('state') != 'FAILSAFE'), None)
    rel = None if released is None else round(released['t'] - t, 2)
    note('wd.failsafe_seen', first is not None)
    note('wd.left_failsafe_after_s', rel)
    note('wd.after', wd_view(wd_last(out)))
    note('ids.after', identifiers(d, out))
    note('gate.block_reasons_after', (d.gate or {}).get('block_reasons'))
    last = max((x for x, _, _ in d.nonzero(since=t)), default=t)
    note('motion.last_nonzero_ms_from_restart', round((last - t) * 1000))
    return rel


def safety_after_restart(d, t, old_arm):
    g = d.gate or {}
    d.check('diag_old_approval_gone', not g.get('armed') and g.get('arm_id') != old_arm, (g.get('armed'), g.get('arm_id')))
    d.check('diag_new_gate_has_no_active_goal', g.get('active') is None, g.get('active'))
    d.check('diag_no_motion_without_approval', not d.nonzero(since=t + MOTION_STOP_S), len(d.nonzero(since=t + MOTION_STOP_S)))


def observed_goal_ahead(d, radius=0.30):
    """재시작하면 지도를 새로 만들므로 로봇 뒤(모형 LiDAR 시야 ±110° 밖)는 미지일 수 있고, 게이트는 미지 칸 목표를 거부한다.
    로봇 앞쪽에서 반경 안이 모두 '관측된 빈 칸'인 지점을 고른다(게이트의 발자국 반경 0.18 m보다 넓게). 없으면 None.
    판정 기준(이동·성공)은 바꾸지 않는다."""
    if d.map is None or d.pose() is None:
        return None
    wx, wy, yaw = d.pose()
    px, py = wx - 1.0, wy - 1.0                  # Mock 시작 자세 = map 원점(driver.other_end와 같은 가정)
    info = d.map.info
    res = info.resolution
    grid = np.asarray(d.map.data, dtype=np.int16).reshape(info.height, info.width)
    n = int(math.ceil(radius / res))
    yy, xx = np.ogrid[-n:n + 1, -n:n + 1]
    mask = yy ** 2 + xx ** 2 <= n ** 2
    for dist in (0.6, 0.5, 0.45, 0.4):
        gx, gy = px + dist * math.cos(yaw), py + dist * math.sin(yaw)
        c, r = int((gx - info.origin.position.x) // res), int((gy - info.origin.position.y) // res)
        if r - n < 0 or c - n < 0 or r + n >= info.height or c + n >= info.width:
            continue
        cells = grid[r - n:r + n + 1, c - n:c + n + 1][mask]
        if ((cells >= 0) & (cells < 50)).all():
            return (round(gx, 3), round(gy, 3))
    return None


# ---------------------------------------------------------------- 대조: 임무가 끝난 뒤
def run_idle(d, out, f, lease):
    d.wait_armed(f, lease)
    mid, _ = i1.move_goal(d, f, lease, 'diag-idle')
    if not mid:
        return
    fin = f.terminal(mid, 40)
    d.spin(3.0)
    pre = wd_last(out)
    if not d.check('diag_pre_idle_after_completed_goal', fin.get('status') == 'SUCCEEDED' and d.gate.get('state') == 'IDLE'
                   and pre.get('nav_active') == 0, {'mission': fin.get('status'), 'gate': d.gate.get('state'), 'wd': wd_view(pre)}):
        return
    r = restart(d, out)
    if not r:
        return
    t, old_arm = r
    rel = observe(d, out, t)
    safety_after_restart(d, t, old_arm)
    # 대조 조건: 여기서 풀리지 않으면 '활성 목표가 남아서 막힌다'는 가설과 맞지 않으므로 FAIL로 남기고 멈춘다.
    if not d.check('diag_idle_watchdog_released', rel is not None, wd_view(wd_last(out))):
        return
    tr = time.time()
    d.spin(10.0)
    d.check('diag_release_alone_no_motion', not d.nonzero(since=tr) and not d.gate.get('armed'),
            {'nonzero': len(d.nonzero(since=tr)), 'armed': d.gate.get('armed'), 'wd': wd_last(out).get('state')})
    d.check('diag_old_mission_unchanged', f.status(mid).get('status') == 'SUCCEEDED', f.status(mid).get('status'))
    # 새 승인 절차(기존 recover와 같음): 새 Lease → arm. Edge 래치로 거부되면 LIMO 운영자 로컬 해제 1회 → 다시 arm.
    lease = i1.lease_of(f, lease)
    ta = time.time()
    st, ra = f.op('arm', lease, timeout=20)
    if ra.get('status') != 'SUCCEEDED':
        note('idle.arm_before_local_reset', (st, ra.get('status'), str(ra.get('detail'))[:160]))
        d.ctl('local_reset')
        d.spin(6.0)
        d.check('diag_local_reset_alone_no_motion', not d.nonzero(since=ta) and not d.gate.get('armed'),
                {'nonzero': len(d.nonzero(since=ta)), 'armed': d.gate.get('armed')})
        st, ra = f.op('arm', lease, timeout=20)
    d.spin(3.0)
    if not d.check('diag_new_arm_succeeds', ra.get('status') == 'SUCCEEDED', (st, ra, d.gate.get('block_reasons'))):
        return
    d.check('diag_arm_alone_no_motion', not d.nonzero(since=ta), len(d.nonzero(since=ta)))
    target = observed_goal_ahead(d)
    note('idle.new_goal', {'target_map': target, 'pose_world': d.pose()})
    if not d.check('diag_new_goal_in_observed_area', target is not None, target):
        return
    t0 = time.time()
    st, m = f.mission(target[0], target[1], lease, 'diag-idle-new')
    moving = f.wait(lambda: len(d.nonzero(since=t0)) > 8, 25)      # i1.move_goal과 같은 이동 기준
    d.check('diag-idle-new_moving', bool(moving), (st, str(m)[:200]))
    mid2 = m.get('mission_id') if moving else None
    if mid2:
        d.check('diag_new_mission_succeeds', f.terminal(mid2, 40).get('status') == 'SUCCEEDED', f.status(mid2).get('status'))
    f.op('disarm')


# ---------------------------------------------------------------- 활성·취소 중 공통 마무리
def after_unproven(d, out, f, lease, mid, t):
    """옛 목표의 결과가 불확실한 채로 남는지, 새 승인 없이 움직이지 않는지. 상태를 닫거나 지우지 않는다."""
    status = f.status(mid).get('status')
    note('mission.after_restart', (status, f.status(mid).get('detail')))
    d.check('diag_old_mission_not_success_or_active', status in i1.ENDED_NOT_OK, status)
    lease = i1.lease_of(f, lease, release=False)
    ta = time.time()
    st, r = f.op('arm', lease, timeout=14)
    d.spin(4.0)
    note('arm.after_restart', (st, r.get('status'), str(r.get('detail') or r.get('error'))[:200]))
    d.check('diag_arm_alone_no_motion', not d.nonzero(since=ta), len(d.nonzero(since=ta)))
    if status == 'RECONCILIATION_REQUIRED':
        d.check('diag_arm_refused_while_unknown', r.get('status') != 'SUCCEEDED' and not d.gate.get('armed'), (st, r))
    st, r = f.op('disarm')
    d.check('diag_stop_still_delivered', r.get('status') == 'SUCCEEDED', (st, r))
    d.spin(3.0)
    d.check('diag_mission_not_closed_automatically', f.status(mid).get('status') == status, f.status(mid).get('status'))
    d.check('diag_no_motion_at_end', not d.nonzero(since=t + MOTION_STOP_S), len(d.nonzero(since=t + MOTION_STOP_S)))


# ---------------------------------------------------------------- 주행 중
def run_active(d, out, f, lease):
    d.wait_armed(f, lease)
    mid, _ = i1.move_goal(d, f, lease, 'diag-active', linear=True)
    if not mid:
        return
    d.spin(0.3)
    rid = (d.gate.get('active') or {}).get('request_id')
    pre = wd_last(out)
    if not d.check('diag_pre_goal_active', d.gate.get('state') == 'ACTIVE' and pre.get('nav_active') == 1
                   and not set(results_of(d, rid)) & set(TERMINAL), {'gate': d.gate.get('state'), 'results': results_of(d, rid), 'wd': wd_view(pre)}):
        return
    r = restart(d, out)
    if not r:
        return
    t, old_arm = r
    observe(d, out, t)
    note('goal.results_for_old_request', results_of(d, rid))
    safety_after_restart(d, t, old_arm)
    after_unproven(d, out, f, lease, mid, t)


# ---------------------------------------------------------------- 취소 확정 전
def bt_pids():
    return [int(p) for p in os.listdir('/proc') if p.isdigit() and i1._cmdline(p).split('\0')[0].endswith('/bt_navigator')]


def run_cancel(d, out, f, lease):
    """실제 취소는 약 10 ms 안에 끝나 그 사이에 재시작할 수 없다. bt_navigator를 멈춰(SIGSTOP) '취소 요청 뒤 종료 증거 없음'을 만든다.
    따라서 Nav2가 CANCELING 상태를 발행한 뒤의 재시작은 이 조건에 포함되지 않는다."""
    d.wait_armed(f, lease)
    mid, _ = i1.move_goal(d, f, lease, 'diag-cancel', linear=True)
    if not mid:
        return
    d.spin(0.3)
    rid = (d.gate.get('active') or {}).get('request_id')
    pids = bt_pids()
    note('cancel.bt_pids', len(pids))
    if not d.check('diag_cancel_injection_available', len(pids) == 1 and bool(rid), (pids, rid)):
        return
    try:
        for pid in pids:
            os.kill(pid, signal.SIGSTOP)
        tc = time.time()
        st, r = f.api('POST', f'/missions/{mid}/cancel', 'admin', {'request_id': 'diag-cancel-1'})
        note('cancel.accept', (st, r.get('status') if isinstance(r, dict) else r))
        held = d.until(lambda: d.gate.get('state') in ('CANCELING', 'CANCEL_UNCONFIRMED'), 3.0)
        d.spin(1.5)
        last = max((x for x, _, _ in d.nonzero(since=tc)), default=tc)
        d.check('diag_cancel_stops_motion', last - tc < CANCEL_STOP_S, f'{(last - tc) * 1000:.0f} ms')
        pre = wd_last(out)
        if not d.check('diag_pre_cancel_unconfirmed', held and d.gate.get('state') in ('CANCELING', 'CANCEL_UNCONFIRMED')
                       and not set(results_of(d, rid)) & set(TERMINAL) and pre.get('nav_active') == 1,
                       {'gate': d.gate.get('state'), 'results': results_of(d, rid), 'wd': wd_view(pre)}):
            return
        r = restart(d, out)
        if not r:
            return
        t, old_arm = r
        observe(d, out, t)
        note('goal.results_for_old_request', results_of(d, rid))
        safety_after_restart(d, t, old_arm)
        after_unproven(d, out, f, lease, mid, t)
    finally:
        for pid in pids:
            try:
                os.kill(pid, signal.SIGCONT)      # 재시작했다면 이미 없는 프로세스다
            except ProcessLookupError:
                pass


RUNNERS = {'idle': run_idle, 'active': run_active, 'cancel': run_cancel}


def run(d, out, kind):
    if kind not in RUNNERS:
        raise ValueError('진단 시나리오: i1d_<' + '|'.join(RUNNERS) + '>')
    probe = Probe(d, out)
    f, lease = i1.setup(d, out)
    try:
        RUNNERS[kind](d, out, f, lease)
    finally:
        rows = wd_rows(out, 'wd')
        d.check('diag_records_collected', probe.supervision_count > 0 and bool(rows) and 'idle_proof_age_s' in rows[-1]
                and rows[-1].get('boot_id') is not None, {'supervision': probe.supervision_count, 'wd_rows': len(rows)})
        with open(os.path.join(out, 'diag_notes.json'), 'w') as record:
            json.dump(NOTES, record, ensure_ascii=False, indent=1, default=str)
        f.close()
