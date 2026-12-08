#!/usr/bin/env python3
"""v4 '안전 보류' 시험(ROS 통신 없음, 가짜 시계·프로세스). 세션 유지·SLAM 보존·주행 중지·자동 재개 없음을 확인한다.
사용: test_v4_hold.py <mapping_worker.py>"""
import importlib.util, sys, tempfile, types
from pathlib import Path
SRC = Path(__file__).resolve().parents[2] / 'overnight_integration_20261127_N9k3/offline_s0/ws/src/limo_robot_agent/limo_robot_agent'
pkg = types.ModuleType('limo_robot_agent'); pkg.__path__ = [str(SRC)]; sys.modules['limo_robot_agent'] = pkg
spec = importlib.util.spec_from_file_location('limo_robot_agent.mw4', sys.argv[1]); m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
T = [100.0]; m.time = types.SimpleNamespace(monotonic=lambda: T[0], time=lambda: 1e9 + T[0], sleep=lambda s: None)
stopped = []; m.stop_owned = lambda p: (stopped.append(p.name), setattr(p, 'dead', True))
R = []


def check(n, c, d=''):
    R.append(bool(c)); print(('PASS ' if c else 'FAIL ') + n + ('' if c else f' :: {d}'))


class Proc:
    def __init__(self, name):
        self.name, self.dead = name, False

    def poll(self):
        return 0 if self.dead else None


def worker(status='MAPPING', err=None, wd=True, motor=True, terminal=True, goal_status='ACCEPTED', real=True):
    stopped.clear()
    w = m.MappingWorker.__new__(m.MappingWorker)
    w.status, w.hold, w.detail, w.real_mode, w.fence = status, None, 'x', real, T[0] + 3
    w.processes = [Proc('slam'), Proc('frontier')]
    w.goal = {'command_id': 'c' * 32, 'status': goal_status} if goal_status else None
    w.state = {'session_id': 's' * 32}; w.root = Path(tempfile.mkdtemp()); (w.root / ('s' * 32)).mkdir(); w.path = w.root / 'state.json'
    w.halts = 0; w.offers = 0; w.err = err
    w.halt_goal = lambda: (setattr(w, 'halts', w.halts + 1), terminal)[1]
    w.offer = lambda: setattr(w, 'offers', w.offers + 1)
    w.motor_path_safe = lambda: motor
    w.robot = types.SimpleNamespace(require_motion_watchdog=True, watchdog_ok=lambda: wd)
    w.real_admission_error = lambda maintaining=False: w.err
    return w


w = worker(); w.supervise(); check('01 정상 → 목표 제공', w.offers == 1 and w.status == 'MAPPING' and w.hold is None)
for e in ('GATE_NOT_NORMAL:STALL_PENDING', 'GATE_NOT_NORMAL:FAILSAFE_SENSOR_TIMEOUT', 'GATE_NOT_NORMAL:STALL_LATCHED', 'WATCHDOG_MODE_NOT_MAPPING',
          'OPERATING_MODE_NOT_MAPPING:FAULT', 'LIDAR_STALE', 'ODOM_STALE', 'OBSTACLE_MEMORY_NOT_HEALTHY'):
    w = worker(err=e); w.supervise()
    check(f'02 {e} → 보류: 상태 MAPPING·목표 취소·SLAM·Frontier 유지', w.status == 'MAPPING' and w.hold == e and w.halts == 1 and not stopped and w.offers == 0 and 'SAFETY HOLD' in w.detail, (w.status, w.hold, stopped))
w = worker(wd=False); w.supervise(); check('03 Watchdog 차단 → 보류', w.hold == 'WATCHDOG_NOT_AUTHORIZED' and w.status == 'MAPPING' and not stopped)
w = worker(err='LIDAR_STALE'); w.supervise(); w.err = None; T[0] += 1; w.fence = T[0] + 3; w.supervise(); w.supervise()
check('04 조건이 회복돼도 자동 해제·자동 목표 없음', w.hold == 'LIDAR_STALE' and w.offers == 0 and w.halts == 1)
check('05 보류 중 frontier_allowed False(목표 전송 거부)', w.frontier_allowed('s' * 32) is False)
w = worker(err='GATE_NOT_NORMAL:FAILSAFE_SENSOR_TIMEOUT', terminal=False); w.supervise()
check('06 목표 종료를 증명 못 하면 UNKNOWN(SLAM 은 유지)', w.status == 'UNKNOWN' and w.hold is None and stopped == ['frontier'] and w.processes[0].name == 'slam', (w.status, stopped))
for e in ('SERVER_DISCONNECTED_OR_STALE', 'LEASE_MISSING', 'LEASE_EXPIRED', 'MOTOR_PATH_UNSAFE', 'WATCHDOG_INPUT_NOT_EXCLUSIVE', 'MOTION_SOURCE_CONFLICT', 'SOMETHING_NEW'):
    w = worker(err=e); w.supervise()
    check(f'07 {e} → UNKNOWN, Frontier 만 종료·SLAM 유지', w.status == 'UNKNOWN' and stopped == ['frontier'] and 'SLAM kept' in w.detail, (w.status, stopped, w.detail))
w = worker(); w.fence = T[0] - 1; w.supervise(); check('08 Lease/서버 fence 만료 → UNKNOWN·SLAM 유지', w.status == 'UNKNOWN' and stopped == ['frontier'])
w = worker(motor=False); w.supervise(); check('09 모터 경로 이상 → UNKNOWN', w.status == 'UNKNOWN')
w = worker(err='LIDAR_STALE', motor=False); w.supervise(); check('10 모터 경로 이상이 보류 사유보다 우선', w.status == 'UNKNOWN')
w = worker(goal_status='RECONCILIATION_REQUIRED'); w.supervise(); check('11 목표 결과 불명 → UNKNOWN', w.status == 'UNKNOWN')
w = worker(); w.processes[1].dead = True; w.supervise(); check('12 Frontier 종료 → UNKNOWN, SLAM 유지', w.status == 'UNKNOWN' and not w.processes[0].dead and len(w.processes) == 1)
w = worker('PAUSED', wd=False); w.supervise(); check('13 PAUSED 에서 Watchdog 차단 → 세션 유지(저장 가능)', w.status == 'PAUSED' and not stopped and w.halts == 0)
w = worker('PAUSED', err='GATE_NOT_NORMAL:FAILSAFE_SENSOR_TIMEOUT'); w.supervise(); check('14 PAUSED 에서 Gate 차단 → 유지', w.status == 'PAUSED')
w = worker('PAUSED', motor=False); w.supervise(); check('15 PAUSED 에서 모터 경로 이상 → UNKNOWN', w.status == 'UNKNOWN')
w = worker(err='LIDAR_STALE'); w.supervise(); w.lose_session('server/lease renewal lost'); check('16 보류 중 Lease 상실 → UNKNOWN·SLAM 유지', w.status == 'UNKNOWN' and w.hold is None and not w.processes[0].dead)
snap_src = Path(sys.argv[1]).read_text(); check('17 상태 보고에 hold·slam_kept', "'hold': getattr(self, 'hold', None)" in snap_src and "'slam_kept'" in snap_src)
w = worker(err='LIDAR_STALE'); w.supervise()
w.operate = m.MappingWorker.operate.__get__(w)
r = w.operate({'action': 'PAUSE', 'session_id': 's' * 32}, w.root / ('s' * 32), 'd' * 32)
check('18 보류 → PAUSE: PAUSED·정지 증거·보류 해제·SLAM 유지', w.status == 'PAUSED' and r[0] == 'OK' and r[1]['goal_terminal'] and w.hold is None and not stopped, (w.status, r, stopped))
r = w.operate({'action': 'STOP', 'session_id': 's' * 32}, w.root / ('s' * 32), 'e' * 32)
check('19 STOP 은 지금처럼 SLAM 까지 종료', r[0] == 'OK' and w.status == 'IDLE' and sorted(stopped) == ['frontier', 'slam'], (r, stopped))
print(f'{sum(R)}/{len(R)} PASS'); sys.exit(0 if all(R) else 1)
