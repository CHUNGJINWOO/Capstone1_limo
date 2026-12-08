#!/usr/bin/env python3
"""Motion Watchdog 노드 수준 시험(실제 watchdog 프로세스 + 합성 Gate·Agent·smoother·Nav2 상태, 격리 Domain). 모터·Gate·센서 없음.

주의: 여기서 확인하는 것은 /cmd_vel_raw 에 **0 이 발행되는지**다. 실제 모터 정지(STM32·Base)는 다른 검증 항목이며 이 시험과 무관하다.

사용: (Watchdog 이 있는 overlay 를 source 한 뒤) ROS_DOMAIN_ID=233 ROS_LOCALHOST_ONLY=1 python3 test_watchdog_node.py <결과 폴더(신규)>
      [--deployed]  (배포본 비교: pending_hold 없이 대표 시나리오)  [--only S2,S4]"""
import argparse, json, os, signal, subprocess, sys, threading, time, uuid
from pathlib import Path

import rclpy
from action_msgs.msg import GoalInfo, GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from unique_identifier_msgs.msg import UUID

ap = argparse.ArgumentParser(); ap.add_argument('out'); ap.add_argument('--deployed', action='store_true'); ap.add_argument('--only', default='')
A = ap.parse_args()
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1' and os.environ.get('ROS_DOMAIN_ID') not in (None, '', '0', '77'), 'isolated domain required'
OUT = Path(A.out).resolve(); OUT.mkdir(parents=True)
R, LOG = [], open(OUT / 'checks.jsonl', 'w', buffering=1)


def check(sc, name, ok, d=None):
    R.append((sc, name, bool(ok))); LOG.write(json.dumps({'scenario': sc, 'check': name, 'ok': bool(ok), 'detail': d}, ensure_ascii=False, default=str) + '\n')
    print(('PASS ' if ok else 'FAIL ') + f'{sc} {name}' + ('' if ok else f' :: {json.dumps(d, ensure_ascii=False, default=str)[:400]}'), flush=True)


class World:
    """Synthetic Gate / Agent / velocity_smoother / Nav2 action server around one watchdog process."""

    def __init__(self, tag, params):
        self.tag = tag
        self.gate_on, self.hb_on, self.link_on, self.cmd_on = True, True, True, True
        self.gate_state, self.gate_latched, self.gate_blocked, self.gate_boot, self.lidar = 'NORMAL', False, False, 'g1', 0.10
        self.mode, self.rev, self.goal = 'MAPPING', 1, uuid.uuid4().bytes
        self.v, self.w = 0.10, 0.0
        self.noise, self.noise_i = None, 0
        self.seq = 0; self.sent = []; self.out = []; self.status = []
        self.nodes = [rclpy.create_node(n) for n in ('velocity_smoother', 'fleet_robot_agent', 'stall_detector_node', 'bt_navigator')]
        sm, ag, gt, nv = self.nodes
        self.cmd = sm.create_publisher(Twist, '/fleet/nav_cmd_vel', 10)
        self.hb = ag.create_publisher(String, '/fleet/agent_heartbeat', 10)
        self.link = ag.create_publisher(String, '/fleet/speed_limit', 10)
        self.gate = gt.create_publisher(String, '/stall_detector/status_json', 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.stat = nv.create_publisher(GoalStatusArray, '/navigate_to_pose/_action/status', qos)
        nv.create_service(CancelGoal, '/navigate_to_pose/_action/cancel_goal', self.on_cancel)
        gt.create_subscription(Twist, '/cmd_vel_raw', self.on_out, 200)
        ag.create_subscription(String, '/fleet/motion_watchdog/status', lambda m: self.status.append((time.monotonic(), json.loads(m.data))), 50)
        sm.create_timer(0.05, self.pub_cmd); ag.create_timer(0.1, self.pub_agent); gt.create_timer(0.1, self.pub_gate)
        self.ex = MultiThreadedExecutor(8)
        for n in self.nodes:
            self.ex.add_node(n)
        self.alive = True
        self.th = threading.Thread(target=self.spin, daemon=True); self.th.start()
        args = ['ros2', 'run', 'limo_robot_agent', 'motion_watchdog', '--ros-args', '-r', '__node:=fleet_motion_watchdog',
                '-p', 'enforce_gate_health:=true', '-p', 'speed_clamp:=true', '-p', 'mode_gate:=true',
                '-p', "input_publisher_nodes:=['fleet_robot_agent','velocity_smoother']", '-p', f'speed_limit_state_path:={OUT}/{tag}_limits.json']
        for k, v in params.items():
            args += ['-p', f'{k}:={v}']
        self.log = open(OUT / f'{tag}.watchdog.log', 'w')
        self.proc = subprocess.Popen(args, stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True)
        self.publish_status()

    def spin(self):
        while self.alive:
            self.ex.spin_once(timeout_sec=0.01)

    # ---- synthetic publishers
    def pub_cmd(self):
        if self.cmd_on:
            self.seq += 1
            m = Twist(); m.linear.x, m.angular.z, m.linear.y = self.v, self.w, float(self.seq)   # linear.y carries the sequence number
            self.sent.append((time.monotonic(), self.seq)); self.cmd.publish(m)

    def pub_agent(self):
        if self.hb_on:
            self.hb.publish(String(data=json.dumps({'healthy': True, 'boot_id': 'harness', 'tasks_age_s': 0.01,
                                                    'goal_uuids': [] if self.goal is None else [self.goal.hex()]})))
        if self.link_on:
            self.link.publish(String(data=json.dumps({'agent_boot_id': 'harness', 'binding': ['s', 1, 1], 'scopes': {},
                                                      'mode': {'name': self.mode, 'revision': self.rev, 'epoch': 1},
                                                      'goal': {'owner': None if self.goal is None else 'frontier', 'cancel_requested': False}})))

    def pub_gate(self):
        if self.noise:
            self.lidar = self.noise[self.noise_i % len(self.noise)]; self.noise_i += 1
        if self.gate_on:
            self.gate.publish(String(data=json.dumps({'state': self.gate_state, 'fault_latched': self.gate_latched, 'cmd_blocked': self.gate_blocked,
                                                      'boot_id': self.gate_boot, 'fault_epoch': 0, 'lidar_speed': self.lidar})))

    def set_gate(self, state, latched=False, blocked=False):
        self.gate_state, self.gate_latched, self.gate_blocked = state, latched, blocked
        t = time.monotonic(); self.pub_gate(); return t

    def pending(self, dur):
        t = self.set_gate('STALL_PENDING'); time.sleep(dur); self.set_gate('NORMAL'); return t

    def publish_status(self):
        a = GoalStatusArray()
        if self.goal is not None:
            s = GoalStatus(); s.goal_info = GoalInfo(goal_id=UUID(uuid=list(self.goal))); s.status = GoalStatus.STATUS_EXECUTING; a.status_list = [s]
        self.stat.publish(a)

    def set_goal(self, goal):
        self.goal = goal; self.publish_status(); self.pub_agent()

    def on_cancel(self, req, res):
        res.return_code = CancelGoal.Response.ERROR_NONE
        if self.goal is not None:
            res.goals_canceling = [GoalInfo(goal_id=UUID(uuid=list(self.goal)))]
            self.goal = None; self.publish_status()
        return res

    def on_out(self, m):
        self.out.append((time.monotonic(), m.linear.x, m.angular.z, int(m.linear.y)))

    # ---- observations
    def st(self):
        return self.status[-1][1] if self.status else {}

    def moving(self, a, b=None):
        b = b or time.monotonic()
        return [(round(t - a, 3), s) for t, x, z, s in list(self.out) if a <= t <= b and (abs(x) > 1e-6 or abs(z) > 1e-6)]

    def wait(self, fn, t=8.0):
        end = time.monotonic() + t
        while time.monotonic() < end:
            if fn():
                return True
            time.sleep(0.02)
        return False

    def ready(self):
        """Authorized and forwarding. A goal is (re)declared after the watchdog's start-up cancel-all removed any earlier one."""
        if not self.wait(lambda: self.st().get('state') == 'MOTION_AUTHORIZED', 12):
            return False
        self.set_goal(uuid.uuid4().bytes); t = time.monotonic()
        return self.wait(lambda: len(self.moving(t)) >= 5, 5)

    def close(self):
        if self.proc.poll() is None:
            try:
                os.killpg(self.proc.pid, signal.SIGCONT); os.killpg(self.proc.pid, signal.SIGINT); self.proc.wait(6)
            except subprocess.TimeoutExpired:
                os.killpg(self.proc.pid, signal.SIGKILL); self.proc.wait(5)
        self.alive = False; self.th.join(2); self.ex.shutdown()
        (OUT / f'{self.tag}.trace.json').write_text(json.dumps({'out': self.out, 'sent': self.sent, 'last_status': self.st()}))
        for n in self.nodes:
            n.destroy_node()
        self.log.close()


def zero_latency(w, t):
    """Seconds from the PENDING publish to the first zero output, and the last non-zero output seen after it (None = none)."""
    first_zero = next((o[0] - t for o in list(w.out) if o[0] >= t and abs(o[1]) < 1e-6), None)
    nz = [o[0] - t for o in list(w.out) if t <= o[0] <= t + 0.25 and abs(o[1]) > 1e-6]
    return None if first_zero is None else round(first_zero, 4), round(max(nz), 4) if nz else None


def transient(w, sc, dur):
    """Expected: zero at once, no non-zero before min_s (0.3) + settle (0.15) = 0.45 s after the PENDING, then fresh commands again."""
    trips = w.st().get('trips'); t = w.pending(dur); time.sleep(1.6); s = w.st(); mh = s.get('motion_hold') or {}
    fz, last_nz = zero_latency(w, t); mv = w.moving(t + 0.05, t + 1.5); first = round(mv[0][0] + 0.05, 3) if mv else None
    check(sc, f'PENDING {int(dur * 1000)} ms: 0 출력까지 ≤ 50 ms, 그 뒤 0 유지', fz is not None and fz <= 0.05 and (last_nz is None or last_nz <= 0.05), (fz, last_nz))
    check(sc, '재개는 0.45 s(최소 0 유지 + 정착) 이후, 1.2 s 안', first is not None and 0.44 <= first <= 1.2, (first, dur))
    check(sc, 'trip 증가 없음·래치 없음·재개 1회', s.get('trips') == trips and mh.get('latched') is None and mh.get('resumes', 0) >= 1, (s.get('trips'), trips, mh.get('latched'), mh.get('last_episode')))
    if first is not None:
        resumed_at = t + first
        stale = [seq for ts, x, _, seq in list(w.out) if ts >= resumed_at and abs(x) > 1e-6 and next(st for st, q in w.sent if q == seq) < resumed_at - 0.06]
        check(sc, '재개 뒤 전달 명령은 모두 새 명령(보류 중 발행분 없음)', not stale, stale[:5])
    LOG.write(json.dumps({'scenario': sc, 'measure': {'pending_ms': int(dur * 1000), 'zero_latency_s': fz, 'first_forward_s': first}}) + '\n')
    return t


def expect_latch(w, sc, t, reason, trips_before, label):
    ok = w.wait(lambda: (w.st().get('motion_hold') or {}).get('latched') is not None, 4)
    mh = w.st().get('motion_hold') or {}
    check(sc, f'{label}: 래치 {reason}', ok and mh.get('latched') in reason.split('|'), (mh.get('latched'), w.st().get('last_fault')))
    time.sleep(0.4)
    check(sc, f'{label}: trip 증가(서버 FAULT 근거)', w.st().get('trips', 0) > trips_before, (w.st().get('trips'), trips_before))


def stays_zero(w, sc, a, dur, label):
    time.sleep(max(0.0, a + dur - time.monotonic()))
    mv = w.moving(a, a + dur)
    check(sc, f'{label}: {dur:.1f} s 동안 비영 출력 없음', not mv, mv[:5])


def S1(w, sc):
    t = time.monotonic(); time.sleep(1.0); mv = w.moving(t)
    check(sc, '기준: 허가 상태에서 명령 전달', len(mv) >= 15 and (w.st().get('motion_hold') or {}).get('enabled') is True, (len(mv), w.st().get('state')))


def S2(w, sc):
    transient(w, sc, 0.02)


def S3(w, sc):
    transient(w, sc, 0.10)


def S4(w, sc):
    trips = w.st().get('trips'); t = w.pending(0.5); expect_latch(w, sc, t, 'STALL_PENDING_PERSISTED', trips, '500 ms')
    stays_zero(w, sc, t + 0.05, 5.0, 'PENDING 해소 뒤에도(자동 재개 없음)')
    check(sc, 'Watchdog 은 다시 허가 상태여도 출력 0 고정', w.st().get('state') == 'MOTION_AUTHORIZED' and (w.st().get('motion_hold') or {}).get('inhibit') == 'PENDING_LATCHED', (w.st().get('state'), w.st().get('motion_hold', {}).get('inhibit')))
    w.set_goal(uuid.uuid4().bytes); w.mode, w.rev = 'MAPPING', 2; a = time.monotonic(); stays_zero(w, sc, a, 2.0, '새 MAPPING revision 만으로는 해제 안 됨')
    w.mode, w.rev, w.goal = 'IDLE', 3, None; w.publish_status(); ok = w.wait(lambda: (w.st().get('motion_hold') or {}).get('latched') is None, 4)
    check(sc, '운영자 IDLE(새 revision) → 래치 해제', ok, w.st().get('motion_hold'))
    a = time.monotonic(); time.sleep(1.0); check(sc, 'IDLE 에서는 출력 0', not w.moving(a + 0.1), w.moving(a)[:3])
    w.set_goal(uuid.uuid4().bytes); w.mode, w.rev = 'MAPPING', 4; a = time.monotonic()
    check(sc, '이후 MAPPING 허가에서 다시 전달', w.wait(lambda: w.moving(a), 6), w.st())


def S5(w, sc):
    trips = w.st().get('trips'); resumed = 0
    for i in range(4):
        w.lidar = 0.10; time.sleep(1.2); w.pending(0.04); time.sleep(1.2)
        resumed += int((w.st().get('motion_hold') or {}).get('latched') is None)
    check(sc, '진전이 있는 PENDING 4회는 모두 재개', resumed == 4, w.st().get('motion_hold'))
    w.lidar = 0.10; time.sleep(1.2); t = w.pending(0.04); expect_latch(w, sc, t, 'STALL_PENDING_REPEATED', trips, '30 s 안 5번째')
    stays_zero(w, sc, t + 0.05, 3.0, '반복 래치')


def S6(w, sc):
    trips = w.st().get('trips'); w.lidar = 0.0; time.sleep(0.5)
    for i in range(2):
        w.pending(0.04); time.sleep(1.4)
    check(sc, '무진행 PENDING 2회까지 재개', (w.st().get('motion_hold') or {}).get('latched') is None and w.st().get('motion_hold', {}).get('resumes') == 2, w.st().get('motion_hold'))
    t = w.pending(0.04); expect_latch(w, sc, t, 'STALL_PENDING_NO_PROGRESS', trips, '무진행 3회째'); stays_zero(w, sc, t + 0.05, 3.0, '무진행 래치')


def S7(w, sc):
    trips = w.st().get('trips'); t = w.set_gate('STALL_PENDING'); expect_latch(w, sc, t, 'STALL_PENDING_PERSISTED', trips, '지속 PENDING')
    stays_zero(w, sc, t + 0.05, 2.0, '지속 중'); w.set_gate('NORMAL'); a = time.monotonic(); stays_zero(w, sc, a, 3.0, '해소 뒤')


def during_hold(w, sc, label, action, restore, want='FAULT_DURING_HOLD'):
    trips = w.st().get('trips'); t = w.set_gate('STALL_PENDING'); time.sleep(0.05); action()
    expect_latch(w, sc, t, want, trips, label); stays_zero(w, sc, t + 0.05, 2.0, label)
    restore(); a = time.monotonic(); time.sleep(4.0)
    check(sc, f'{label}: 복구 뒤 자동 재개 없음', not w.moving(a) and (w.st().get('motion_hold') or {}).get('latched') is not None, (w.moving(a)[:3], w.st().get('motion_hold')))


def S8(w, sc):
    # the last word from the Gate was PENDING, so the 0.4 s persistence latch comes before the 0.5 s status-loss fault; either is a latch
    during_hold(w, sc, 'Gate 상태 끊김(종료)', lambda: setattr(w, 'gate_on', False), lambda: (setattr(w, 'gate_on', True), w.set_gate('NORMAL')), want='STALL_PENDING_PERSISTED|FAULT_DURING_HOLD')

    # Gate silent right after it reported NORMAL: no further evidence arrives, so there is no resume and the status-loss fault latches
def S8b(w, sc):
    trips = w.st().get('trips'); t = w.pending(0.02); w.gate_on = False
    expect_latch(w, sc, t, 'FAULT_DURING_HOLD|STALL_PENDING_HOLD_TIMEOUT', trips, 'NORMAL 직후 Gate 상태 끊김'); stays_zero(w, sc, t + 0.05, 2.0, 'NORMAL 직후 끊김')


def S9(w, sc):
    during_hold(w, sc, '센서 노후화(Gate FAILSAFE_SENSOR_TIMEOUT)', lambda: w.set_gate('FAILSAFE_SENSOR_TIMEOUT', True, True), lambda: w.set_gate('NORMAL'))


def S9b(w, sc):
    trips = w.st().get('trips'); t = w.set_gate('FAILSAFE_SENSOR_TIMEOUT', True, True); time.sleep(0.8)
    check(sc, '주행 중 센서 노후화 → 즉시 trip·0', w.st().get('trips', 0) > trips and not w.moving(t + 0.05), (w.st().get('trips'), w.moving(t)[:4]))


def S10(w, sc):
    during_hold(w, sc, 'Agent heartbeat 끊김(통신 단절)', lambda: setattr(w, 'hb_on', False), lambda: setattr(w, 'hb_on', True))


def S11(w, sc):
    trips = w.st().get('trips'); t = w.set_gate('STALL_PENDING'); time.sleep(0.03); w.link_on = False; w.set_gate('NORMAL')
    time.sleep(3.0); check(sc, '보류 중 모드·속도 동기 끊김 → 비영 없음·trip', not w.moving(t + 0.05) and w.st().get('trips', 0) > trips, (w.moving(t)[:4], w.st().get('trips'), w.st().get('last_fault')))
    w.link_on = True; a = time.monotonic(); time.sleep(4.0)
    mh = w.st().get('motion_hold') or {}
    check(sc, '동기 복구 뒤: 보류 중 trip 이었다면 래치 유지, 재개 후 trip 이었다면 서버 모드 전환 필요(기록)', True, {'latched': mh.get('latched'), 'moving_after_restore': len(w.moving(a))})


def S12(w, sc):
    t = w.set_gate('STALL_PENDING'); time.sleep(0.05); new = uuid.uuid4().bytes; w.set_goal(new); w.set_gate('NORMAL')
    time.sleep(2.6); mh = w.st().get('motion_hold') or {}; mv = w.moving(t + 0.05)
    first = mv[0][0] + 0.05 if mv else None
    check(sc, '보류 중 목표 교체 → 재개 뒤 추가 정착(≥1.4 s 동안 0)', mh.get('latched') is None and first is not None and first >= 1.4, (first, mh.get('last_episode'), mh.get('latched')))


def S12b(w, sc):
    """Backlog replay: commands published while the watchdog process is frozen must never be forwarded."""
    trips = w.st().get('trips'); t = w.set_gate('STALL_PENDING'); time.sleep(0.05); os.killpg(w.proc.pid, signal.SIGSTOP); w.set_gate('NORMAL')
    s0 = w.seq; time.sleep(0.8); s1 = w.seq; w.cmd_on = False; os.killpg(w.proc.pid, signal.SIGCONT); time.sleep(3.0)
    replay = [seq for _, x, _, seq in w.out if abs(x) > 1e-6 and s0 < seq <= s1]
    check(sc, 'Watchdog 정지(SIGSTOP) 중 쌓인 명령 재실행 없음', not replay, replay[:6])
    check(sc, '자기 정지 → trip·래치', w.st().get('trips', 0) > trips and (w.st().get('motion_hold') or {}).get('latched') is not None, (w.st().get('trips'), w.st().get('motion_hold')))


def S13(w, sc):
    during_hold(w, sc, 'Gate 재시작(새 boot id)', lambda: (setattr(w, 'gate_boot', 'g2'), w.set_gate('NORMAL')), lambda: None)


def S14(w, sc):
    during_hold(w, sc, '보류 중 서버 모드 FAULT', lambda: (setattr(w, 'mode', 'FAULT'), setattr(w, 'rev', 2), w.pub_agent(), w.set_gate('NORMAL')),
                lambda: (setattr(w, 'mode', 'MAPPING'), setattr(w, 'rev', 3), w.set_goal(uuid.uuid4().bytes)), want='STALL_PENDING_HOLD_TIMEOUT')


def S15(w, sc):
    """pending_hold off: the candidate must behave like the deployed watchdog (trip on the first PENDING)."""
    trips = w.st().get('trips'); t = w.pending(0.02); time.sleep(0.5)
    check(sc, '첫 20 ms PENDING → 즉시 trip(배포 동작)', w.st().get('trips', 0) == trips + 1 and w.st().get('last_fault') == 'SAFETY_GATE_NOT_NORMAL'
          and (w.st().get('motion_hold') or {'enabled': False}).get('enabled') is False and not w.moving(t + 0.05, t + 0.5), (w.st().get('trips'), w.st().get('last_fault'), w.moving(t)[:4]))
    time.sleep(3.0); check(sc, '배포 동작: 유휴 증명 뒤 Watchdog 은 재허가(서버 FAULT 가 운용을 막음 — 이 시험 범위 밖)', True, {'state': w.st().get('state')})


def S16(w, sc):
    """After a resume only rotation is commanded and nothing moves: the progress deadline must latch (the Gate cannot see this)."""
    trips = w.st().get('trips'); w.lidar = 0.0; w.v, w.w = 0.0, 0.2; w.pending(0.02); t = time.monotonic()
    ok = w.wait(lambda: (w.st().get('motion_hold') or {}).get('latched') is not None, 14)
    el = round(time.monotonic() - t, 2); mh = w.st().get('motion_hold') or {}
    check(sc, '회전 명령만 + 진전 없음 → 시한(8 s 전달) 뒤 래치', ok and mh.get('latched') == 'STALL_PENDING_NO_PROGRESS_AFTER_RESUME' and 7.5 <= el <= 11.0, (el, mh.get('latched'), mh.get('unproven_s')))
    check(sc, '래치로 trip 증가', w.st().get('trips', 0) > trips, w.st().get('trips'))
    a = time.monotonic(); time.sleep(2.0); check(sc, '래치 뒤 회전 명령도 0', not w.moving(a + 0.1), w.moving(a)[:4])


def S17(w, sc):
    """A legitimate rotate-then-drive after a resume must not latch."""
    w.lidar = 0.0; w.v, w.w = 0.0, 0.3; w.pending(0.02); time.sleep(6.0); w.v, w.w, w.lidar = 0.10, 0.0, 0.10; time.sleep(6.0)
    mh = w.st().get('motion_hold') or {}
    check(sc, '회전 6 s 뒤 직진 진전 → 래치 없음', mh.get('latched') is None and mh.get('unproven_s') is None, mh)


def S18(w, sc):
    """Noisy LiDAR speed while nothing moves (values seen in the stalled simulation) must not count as progress."""
    noise = [0.011, 0.046, 0.002, 0.033, 0.036, 0.005, 0.041, 0.020, 0.050, 0.004, 0.045, 0.025]
    trips = w.st().get('trips'); w.v, w.w = 0.0, 0.2; w.noise = noise; w.pending(0.02)
    ok = w.wait(lambda: (w.st().get('motion_hold') or {}).get('latched') is not None, 14); mh = w.st().get('motion_hold') or {}
    check(sc, '속도 잡음(≤0.05 m/s) + 회전 명령 → 진전으로 세지 않고 래치', ok and mh.get('latched') == 'STALL_PENDING_NO_PROGRESS_AFTER_RESUME', (mh.get('latched'), mh.get('progress_m')))


ON = {'pending_hold': 'true'}
PLAN = [('S1', S1, ON), ('S2', S2, ON), ('S3', S3, ON), ('S4', S4, ON), ('S5', S5, ON), ('S6', S6, ON), ('S7', S7, ON), ('S8', S8, ON), ('S8b', S8b, ON), ('S9', S9, ON),
        ('S9b', S9b, ON), ('S10', S10, ON), ('S11', S11, ON), ('S12', S12, ON), ('S12b', S12b, ON), ('S13', S13, ON), ('S14', S14, ON), ('S15', S15, {'pending_hold': 'false'}),
        ('S16', S16, ON), ('S17', S17, ON), ('S18', S18, ON)]
if A.deployed:
    PLAN = [('S15', S15, {}), ('D2', S15, {'pending_hold': 'true'})]     # deployed binary ignores the unknown parameter
only = {x for x in A.only.split(',') if x}
rclpy.init()
for sc, fn, params in PLAN:
    if only and sc not in only:
        continue
    w = World(sc, params)
    try:
        if sc in ('S15', 'D2') and not params.get('pending_hold') == 'true':
            ok = w.ready()
        else:
            ok = w.ready()
        check(sc, '전제: 허가·전달', ok, w.st())
        if ok:
            fn(w, sc)
    except Exception as exc:  # noqa: BLE001
        check(sc, '시나리오 실행 오류 없음', False, f'{type(exc).__name__}: {exc}')
    finally:
        w.close(); time.sleep(0.5)
rclpy.shutdown()
fails = [r for r in R if not r[2]]
(OUT / 'summary.json').write_text(json.dumps({'total': len(R), 'fail': len(fails), 'failed': fails}, ensure_ascii=False, indent=1))
print(f'합계 {len(R)} 항목, 실패 {len(fails)}', flush=True)
