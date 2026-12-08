#!/usr/bin/env python3
"""Watchdog/Agent 의 STALL_PENDING 유지 후보 단위 시험(ROS 통신 없음, 객체 메서드 직접 호출).
사용: test_stall_pending_tolerance.py <motion_watchdog.py> <mapping_worker.py>"""
import importlib.util, json, sys, time, types
from pathlib import Path
SRC = Path(__file__).resolve().parents[1] / 'ws/src/limo_robot_agent/limo_robot_agent'
pkg = types.ModuleType('limo_robot_agent'); pkg.__path__ = [str(SRC)]; sys.modules['limo_robot_agent'] = pkg


def load(path, name):
    spec = importlib.util.spec_from_file_location(f'limo_robot_agent.{name}', path)
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m); return m


wdm = load(sys.argv[1], 'wd_under_test'); mwm = load(sys.argv[2], 'mw_under_test')
R = []


def check(name, cond):
    R.append(cond); print(('PASS ' if cond else 'FAIL ') + name)


def watchdog(state):
    w = wdm.MotionWatchdog.__new__(wdm.MotionWatchdog)
    w.enforce_gate_health = True; w.gate_generation = None; w.gate_healthy = False; w.state = state; w.gate_t = None; w.idle_proof_t = None
    w.trips = []
    w.gate_pending_since = None
    w.to = lambda st, why: (w.trips.append((st, why)), setattr(w, 'state', st))
    w._publish_zero = lambda: None
    return w


def msg(state, latched=False, blocked=False, epoch=1, boot='g1'):
    return types.SimpleNamespace(data=json.dumps({'state': state, 'fault_latched': latched, 'cmd_blocked': blocked, 'boot_id': boot, 'fault_epoch': epoch}))


w = watchdog(wdm.AUTHORIZED); w.on_gate(msg('NORMAL')); w.on_gate(msg('STALL_PENDING')); w.on_gate(msg('NORMAL'))
check('허가 중 짧은 PENDING → 허가 유지', w.state == wdm.AUTHORIZED and not w.trips)
w = watchdog(wdm.AUTHORIZED); w.on_gate(msg('NORMAL')); w.on_gate(msg('STALL_PENDING')); w.gate_pending_since -= 2.5; w.on_gate(msg('STALL_PENDING'))
check('PENDING 2 s 초과 → FAILSAFE', w.state == wdm.FAILSAFE)
w = watchdog(wdm.AUTHORIZED); w.on_gate(msg('NORMAL')); w.on_gate(msg('STALL_PENDING')); w.on_gate(msg('STALL_LATCHED', latched=True))
check('PENDING 뒤 STALL_LATCHED → 즉시 FAILSAFE', w.state == wdm.FAILSAFE)
for label, kw in (('cmd_blocked', dict(blocked=True)), ('fault_latched', dict(latched=True)), ('세대 변경', dict(epoch=2)), ('Gate 재시작', dict(boot='g2'))):
    w = watchdog(wdm.AUTHORIZED); w.on_gate(msg('NORMAL')); w.on_gate(msg('STALL_PENDING', **kw))
    check(f'PENDING + {label} → FAILSAFE', w.state == wdm.FAILSAFE)
for bad in ('FAILSAFE_SENSOR_TIMEOUT', 'FAILSAFE_ICP_DEGRADED', 'INITIALIZING'):
    w = watchdog(wdm.AUTHORIZED); w.on_gate(msg('NORMAL')); w.on_gate(msg(bad, latched=bad != 'INITIALIZING'))
    check(f'{bad} → FAILSAFE', w.state == wdm.FAILSAFE)
w = watchdog(wdm.LOCKED); w.on_gate(msg('NORMAL')); w.on_gate(msg('STALL_PENDING'))
check('잠금(LOCKED) 상태의 PENDING 은 정상으로 보지 않음(재무장 근거 불가)', w.gate_healthy is False)
w = watchdog(wdm.AUTHORIZED); w.on_gate(msg('STALL_PENDING'))
check('직전 정상 없이 시작한 PENDING → FAILSAFE', w.state == wdm.FAILSAFE)

w = watchdog(wdm.AUTHORIZED); w.on_gate(msg('NORMAL')); w.on_gate(msg('STALL_PENDING')); w.on_gate(msg('NORMAL'))
if getattr(w, 'gate_pending_since', None) is not None:
    w.gate_pending_since -= 5.0     # 이전 구간이 지워지지 않았다면 두 번째 구간이 시간 초과로 보인다
w.on_gate(msg('STALL_PENDING')); w.on_gate(msg('NORMAL'))
check('두 번의 짧은 PENDING(첫 구간 5 s 전) → 허가 유지', w.state == wdm.AUTHORIZED and not w.trips)
m = mwm.MappingWorker.__new__(mwm.MappingWorker)
ok = getattr(m, '_gate_status_ok', None)
if ok:
    check('Agent: NORMAL 허용', ok({'status': 'NORMAL'}))
    check('Agent: PENDING 직후 허용', ok({'status': 'STALL_PENDING'}))
    m.gate_pending_since -= 2.5
    check('Agent: PENDING 2 s 초과 거부', not ok({'status': 'STALL_PENDING'}))
    ok({'status': 'NORMAL'}); ok({'status': 'STALL_PENDING'}); m.gate_pending_since -= 5.0; m.gate_pending_last -= 5.0
    check('Agent: 오래 평가하지 않은 뒤의 PENDING 은 새 구간', ok({'status': 'STALL_PENDING'}))
    check('Agent: STALL_LATCHED 거부', not ok({'status': 'STALL_LATCHED'}))
    check('Agent: STALE 거부', not ok({'status': 'STALE'}))
else:
    check('Agent: _gate_status_ok 존재(후보)', False)
print(f'{sum(R)}/{len(R)} PASS'); sys.exit(0 if all(R) else 1)
