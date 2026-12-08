"""[D28 v5] 온보드 지도 기반 자율주행(NAV) 프로파일의 임무 전 확인과 진행 중 감시.

옛 Safety Gate 증거(`verify_navigation_execution`·`check_active_goal_safety`) 대신 온보드 근거를 쓴다:
  - 위치 추정: 기존 LocalizationWorker가 CONFIRMED(요청 지도·초기 위치 순번과 같음; 정합률·분산 근거는 그 작업기가 판정)
  - 안전 계층: light_safety의 /safety/status(NORMAL, 래치 없음, 신선) + 모터 경로 판정(LOCKED 또는 승인된 ARMED)
  - 서버 문맥: 서버가 발급한 safety_context의 부트·세션·Lease·시각·지도·위치·안전 epoch가 지금 값과 같을 것
세션·계약·Lease 검사는 기존 규칙(옛 함수들의 같은 부분)을 그대로 옮겼다. 새 판정 알고리즘은 없다.
"""
import math
import time

from .safety_protocol import parse_safety_context

FACTS_FRESH_S = 2.0


def _finite(v):
    return type(v) in (int, float) and math.isfinite(v)


def stack_problem(robot, sc=None):
    """지금 이 순간의 온보드 조건 문제 코드(없으면 None). 캐시된 그래프 사실만 쓴다(조회 없음)."""
    w = getattr(robot, 'onboard_loc', None)
    if w is None or w.status != 'CONFIRMED' or not w.request:
        return 'LOCALIZATION_NOT_CONFIRMED'
    f = robot.onboard_facts(max_age=FACTS_FRESH_S)
    if f is None:
        return 'GRAPH_FACTS_STALE'
    if f[1][1]:
        return f[1][1]
    if not f[4]:
        return 'NAV2_NOT_READY'                 # NavigateToPose 서버가 active가 아님(초기 포즈 전에는 정상: 구동·목적지 수락 보류)
    if f[2] != 1:
        return 'AUTHORITY_PUBLISHER_NOT_UNIQUE'
    status, age = robot.safety_status()
    if status is None or age is None or not 0 <= age <= 1.0:
        return 'SAFETY_STATUS_STALE_OR_MISSING'
    if status.get('state') != 'NORMAL' or status.get('latched') is not False:
        return 'SAFETY_NOT_NORMAL:' + str(status.get('reason'))[:60]
    if sc is not None:
        try:
            same = (sc['map_version_id'] == w.request['map_version_id'] and sc['map_epoch'] == int(w.request['request_id'])
                    and sc['localization_epoch'] == int(w.applied_seq) and sc['fault_epoch'] == robot.onboard_safety_epoch
                    and sc['gate_boot_id'] == robot.onboard_safety_boot and sc['operation_mode'] == 'NAVIGATION'
                    and sc['operation_revision'] == 1)
        except (KeyError, TypeError, ValueError):
            same = False
        if not same:
            return 'SAFETY_CONTEXT_CHANGED'
    return None


def verify(robot, cmd):
    """(ok, ack_status, detail, parsed_safety_context). 임무를 Nav2에 보내기 직전(여러 번 호출됨)의 확인."""
    if not isinstance(cmd, dict) or cmd.get('robot_id') != robot.robot_id or cmd.get('owner_boot_id') != robot.agent_boot_id:
        return False, 'REJECTED', 'OWNERSHIP_MISMATCH: robot_id or owner_boot_id mismatch', None
    payload = cmd.get('payload')
    if not isinstance(payload, dict):
        return False, 'REJECTED', 'BAD_PAYLOAD: payload missing', None
    sc, err = parse_safety_context(payload.get('safety_context'))
    if sc is None:
        return False, 'REJECTED', err, None
    if sc['agent_boot_id'] != robot.agent_boot_id:
        return False, 'REJECTED', 'SESSION_MISMATCH: agent_boot_id changed since admission', None
    ss = robot._session_context()
    if ss.get('connected') is not True or sc['server_boot_id'] != ss.get('server_boot_id'):
        return False, 'REJECTED', 'SESSION_MISMATCH: disconnected or server_boot_id changed', None
    stamp = cmd.get('contract_generation')
    if stamp is not None and ss.get('contract_generation') != stamp:
        return False, 'REJECTED', 'CONTRACT_GENERATION_CHANGED: server contract was invalidated after this command was received', None
    now = time.time()
    if not (_finite(cmd.get('issued_at')) and _finite(cmd.get('expires_at'))) or float(cmd['issued_at']) > now + 5 or float(sc['issued_at']) > now + 5:
        return False, 'REJECTED', 'CLOCK_SKEW_OR_BAD_TIMESTAMPS', None
    if now >= float(cmd['expires_at']) or now >= float(sc['expires_at']):
        return False, 'EXPIRED', 'EXPIRED: command or safety_context expired before Nav2 submission', None
    g = payload.get('goal')
    if not isinstance(g, dict) or g.get('frame_id') != 'map' or not all(_finite(g.get(k)) for k in ('x', 'y')) or not _finite(g.get('yaw_rad', 0.0)):
        return False, 'REJECTED', "BAD_GOAL: goal frame must be 'map' with finite x, y, yaw_rad", None
    if robot.active is not None:
        return False, 'REJECTED', f"BUSY: mission {robot.active.get('mission_id')} is still active", None
    ng = robot._nav2_goals()
    if ng.get('active_count') != 0 or ng.get('active_goal_uuids'):
        return False, 'REJECTED', 'NAV2_NOT_IDLE: active Nav2 goal already present', None
    lease = ss.get('lease') or {}
    if lease.get('owner') != sc['lease_owner'] or lease.get('epoch') != sc['lease_epoch']:
        return False, 'REJECTED', 'LEASE_MISMATCH: lease owner or epoch changed', None
    problem = stack_problem(robot, sc)
    if problem:
        return False, 'REJECTED', f'ONBOARD_NOT_READY: {problem}', None
    return True, 'OK', 'verified', sc


def goal_fault(robot, active):
    """진행 중인 목표를 취소해야 하면 사유 문자열(없으면 None). 서버·Lease·계약 규칙은 옛 check_active_goal_safety와 같다."""
    sc = active.get('safety_context') if isinstance(active, dict) else None
    if not isinstance(sc, dict):
        return None
    now = time.time()
    ss = robot._session_context()
    if ss.get('reconciliation_required') is True:
        return 'SERVER_RECONCILIATION_REQUIRED'
    from .safety_protocol import server_contract_valid
    if not server_contract_valid(ss):
        return 'SERVER_CONTRACT_INVALID'
    stamp = active.get('contract_generation')
    if stamp is not None and ss.get('contract_generation') != stamp:
        return 'SERVER_CONTRACT_INVALID'
    age = ss.get('last_state_age_s')
    if ss.get('connected') is not True or not _finite(age) or age > robot.disconnect_cancel_after_s or ss.get('server_boot_id') != sc.get('server_boot_id'):
        return 'SERVER_DISCONNECTED_OR_RESTARTED'
    lease = ss.get('lease')
    if (not isinstance(lease, dict) or lease.get('owner') != sc.get('lease_owner') or lease.get('epoch') != sc.get('lease_epoch')
            or not _finite(lease.get('expires_at')) or float(lease['expires_at']) <= now):
        return 'LEASE_REVOKED_OR_EXPIRED'
    if now > float(sc['expires_at']):
        return 'SAFETY_CONTEXT_EXPIRED'
    problem = stack_problem(robot, sc)
    if problem:
        # 그래프 조회가 잠깐 늦은 것만으로는 취소하지 않는다(권한은 이미 보류). 6 s 넘게 죽어 있으면 취소.
        if problem == 'GRAPH_FACTS_STALE' and robot.onboard_facts(max_age=6.0) is not None:
            return None
        return 'ONBOARD_' + problem
    return None


def authority(robot):
    """/safety/authority 값: 진행 중인 임무가 있고 모든 조건이 지금 충족될 때만 true. 그 밖(대기·취소 중·종료·위치 미확인)은 false."""
    a = robot.active
    if not isinstance(a, dict) or a.get('terminal_status') is not None or a.get('cancel_requested') or a.get('reconciliation_required'):
        return False
    ss = robot._session_context()
    if ss.get('connected') is not True:
        return False
    sc = a.get('safety_context')
    lease = ss.get('lease') or {}
    if not isinstance(sc, dict) or lease.get('owner') != sc.get('lease_owner') or lease.get('epoch') != sc.get('lease_epoch'):
        return False
    if not _finite(lease.get('expires_at')) or float(lease['expires_at']) <= time.time():
        return False
    return stack_problem(robot, sc) is None
