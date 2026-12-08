#!/usr/bin/env python3
"""v3 후보 시험(ROS 통신 없음, 가짜 시계): STALL_PENDING 용인 범위·떨림·즉시 차단, Agent 의 유지 감시 전용 유예.
사용: test_v3.py <motion_watchdog.py> <mapping_worker.py>   (배포본·야간 후보 v2·v3 를 같은 시험으로 비교한다)"""
import importlib.util, inspect, json, sys, types
from pathlib import Path
SRC = Path(__file__).resolve().parents[2] / 'overnight_integration_20261127_N9k3/offline_s0/ws/src/limo_robot_agent/limo_robot_agent'
pkg = types.ModuleType('limo_robot_agent'); pkg.__path__ = [str(SRC)]; sys.modules['limo_robot_agent'] = pkg


def load(path, name):
    spec = importlib.util.spec_from_file_location(f'limo_robot_agent.{name}', path)
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m); return m


wdm = load(sys.argv[1], 'wd_under_test'); mwm = load(sys.argv[2], 'mw_under_test')
T = [100.0]; clock = types.SimpleNamespace(monotonic=lambda: T[0], time=lambda: 1e9 + T[0], sleep=lambda s: None); wdm.time = clock; mwm.time = clock
R = []


def check(name, cond, d=''):
    R.append(bool(cond)); print(('PASS ' if cond else 'FAIL ') + name + ('' if cond else f' :: {d}'))


def watchdog(state=None):
    w = wdm.MotionWatchdog.__new__(wdm.MotionWatchdog)
    w.enforce_gate_health = True; w.gate_generation = None; w.gate_healthy = False; w.state = state or wdm.AUTHORIZED; w.gate_t = None; w.idle_proof_t = None
    w.trips = []; w.gate_pending_since = None; w._publish_zero = lambda: None
    w.to = lambda st, why: (w.trips.append((round(T[0], 3), why)), setattr(w, 'state', st))
    return w


def msg(state, latched=False, blocked=False, epoch=1, boot='g1'):
    return types.SimpleNamespace(data=json.dumps({'state': state, 'fault_latched': latched, 'cmd_blocked': blocked, 'boot_id': boot, 'fault_epoch': epoch}))


def feed(w, state, dur, dt=0.02, **kw):
    for _ in range(max(1, int(round(dur / dt)))):
        w.on_gate(msg(state, **kw)); T[0] += dt


def trip_time(pattern):
    """pattern: [(state, dur)] 반복 입력에서 첫 FAILSAFE 까지 시간(없으면 None)."""
    w = watchdog(); feed(w, 'NORMAL', 0.2); t0 = T[0]
    for _ in range(200):
        for s, d in pattern:
            feed(w, s, d)
            if w.trips:
                return round(w.trips[0][0] - t0, 3)
    return None


T[0] += 100; check('01 0.36 s PENDING(실차 95 %) → 유지', trip_time([('STALL_PENDING', 0.36), ('NORMAL', 20)]) is None)
t = trip_time([('STALL_PENDING', 3.0)]); check('02 계속 PENDING(실제 stall) → 0.5 s 안팎 차단(Gate 1.5 s 래치보다 먼저)', t is not None and 0.5 <= t <= 0.56, t)
T[0] += 100; t = trip_time([('STALL_PENDING', 0.3), ('NORMAL', 0.04)]); check('03 떨림(0.3 s PENDING 반복) → 누적 한도에서 차단', t is not None and t <= 2.6, t)
T[0] += 100; w = watchdog(); feed(w, 'NORMAL', .2)
for _ in range(10):
    feed(w, 'STALL_PENDING', 0.3); feed(w, 'NORMAL', 6.0)
check('04 5 s 넘게 떨어진 짧은 PENDING 10회 → 유지(누적이 창 밖으로)', not w.trips, w.trips)
for label, kw in (('cmd_blocked', dict(blocked=True)), ('fault_latched', dict(latched=True)), ('세대 변경', dict(epoch=2)), ('Gate 재시작', dict(boot='g2'))):
    T[0] += 100; w = watchdog(); feed(w, 'NORMAL', .1); w.on_gate(msg('STALL_PENDING', **kw))
    check(f'05 PENDING + {label} → 즉시 FAILSAFE', w.state == wdm.FAILSAFE)
for bad in ('STALL_LATCHED', 'FAILSAFE_SENSOR_TIMEOUT', 'FAILSAFE_ICP_DEGRADED', 'INITIALIZING', 'RECOVERING_REVERSE'):
    T[0] += 100; w = watchdog(); feed(w, 'NORMAL', .1); w.on_gate(msg(bad, latched=bad.startswith(('STALL_L', 'FAIL'))))
    check(f'06 {bad} → 즉시 FAILSAFE', w.state == wdm.FAILSAFE)
T[0] += 100; w = watchdog(); feed(w, 'NORMAL', .1); feed(w, 'STALL_PENDING', .2); w.on_gate(msg('STALL_LATCHED', latched=True))
check('07 PENDING 중 래치 → 즉시', w.state == wdm.FAILSAFE)
T[0] += 100; w = watchdog(wdm.LOCKED); feed(w, 'NORMAL', .1); w.on_gate(msg('STALL_PENDING'))
check('08 LOCKED 에서 PENDING 은 재무장 근거 불가', w.gate_healthy is False)
T[0] += 100; w = watchdog(); w.on_gate(msg('STALL_PENDING'))
check('09 직전 정상 없이 PENDING → FAILSAFE', w.state == wdm.FAILSAFE)

# ---- Agent
m = mwm.MappingWorker.__new__(mwm.MappingWorker)
sig = inspect.signature(mwm.MappingWorker.real_admission_error)
check('10 real_admission_error(maintaining=False 기본)', 'maintaining' in sig.parameters and sig.parameters['maintaining'].default is False, str(sig))


class A:
    def is_execution_allowed(self):
        return True

    def session_snapshot(self):
        return {'lease': {'owner': 'o', 'epoch': 1, 'expires_at': 2e9}, 'operating_mode': {'mode': 'MAPPING', 'revision': 3}}


def agent(mp, gate_status='NORMAL', **gate_kw):
    m = mwm.MappingWorker.__new__(mwm.MappingWorker); m.agent = A(); m.grant_pending_since = None
    gate = {'rx_fresh': True, 'source_fresh': True, 'status': gate_status, 'fault_latched': False, 'cmd_blocked': False, **gate_kw}
    m.robot = types.SimpleNamespace(watchdog_ok=lambda: True, motion_watchdog=(0, {'mode_policy': mp}), _gate_evaluation=lambda: gate, _age=lambda k: 0.01)
    m.locked = lambda: True; m.motor_path_safe = lambda: True; m.use_obstacle_memory = False
    return m


OKMP = {'enabled': True, 'mode': 'MAPPING', 'nav_input_ok': True, 'manual_input_ok': True}
PEND = {'enabled': True, 'mode': None, 'last_reject': 'GRANT_AWAITING_SECOND_MESSAGE', 'nav_input_ok': True, 'manual_input_ok': True}


def err(m, **kw):
    try:
        e = m.real_admission_error(**kw)
    except TypeError:
        return 'NO_PARAM'
    return e


base = err(agent(OKMP), maintaining=True)
check('11 시험 대역: 정상 상태는 오류 없음', base in (None,), base)
check('12 시작·전송 검사는 허가 대기를 거부(배포본과 동일)', err(agent(PEND), maintaining=False) == 'WATCHDOG_MODE_NOT_MAPPING')
check('13 유지 감시는 허가 대기 유예', err(agent(PEND), maintaining=True) is None, err(agent(PEND), maintaining=True))
a = agent(PEND); err(a, maintaining=True); T[0] += 1.2
check('14 허가 대기 1 s 초과 → 거부', err(a, maintaining=True) == 'WATCHDOG_MODE_NOT_MAPPING')
check('15 다른 사유의 mode None → 거부', err(agent({**PEND, 'last_reject': 'PUBLISHER_OR_BOOT_MISMATCH'}), maintaining=True) == 'WATCHDOG_MODE_NOT_MAPPING')
check('16 시작·전송 검사는 STALL_PENDING 거부', str(err(agent(OKMP, 'STALL_PENDING'), maintaining=False)).startswith('GATE_NOT_NORMAL'))
a = agent(OKMP, 'STALL_PENDING'); check('17 유지 감시는 STALL_PENDING 짧게 유예', err(a, maintaining=True) is None)
T[0] += 0.3; err(a, maintaining=True); T[0] += 0.3; err(a, maintaining=True); T[0] += 0.3
check('18 유지 감시 PENDING 0.8 s 초과 → 거부', str(err(a, maintaining=True)).startswith('GATE_NOT_NORMAL'))
for kw in (dict(fault_latched=True), dict(cmd_blocked=True), dict(rx_fresh=False)):
    check(f'19 PENDING + {list(kw)[0]} → 거부', str(err(agent(OKMP, 'STALL_PENDING', **kw), maintaining=True)).startswith('GATE_NOT_NORMAL'))
for s in ('STALL_LATCHED', 'FAILSAFE_SENSOR_TIMEOUT', 'STALE'):
    check(f'20 {s} → 거부', str(err(agent(OKMP, s), maintaining=True)).startswith('GATE_NOT_NORMAL'))
print(f'{sum(R)}/{len(R)} PASS'); sys.exit(0 if all(R) else 1)
