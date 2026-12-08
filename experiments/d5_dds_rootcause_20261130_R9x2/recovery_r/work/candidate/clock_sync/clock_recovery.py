"""시계 래치의 운영자 복구(R) — 판단 로직(ROS 없음, 단위 시험 가능).

무엇: 시계 근거가 한 번 실패해 래치된 뒤, Central 프로세스와 SLAM 지도를 그대로 둔 채 **운영자의 요청으로만** 시계 감시를 새 세대로
      다시 시작하게 한다. 이 모듈은 "요청을 받아도 되는가", "어느 순서로 무엇을 버리는가", "언제 실패로 끝내는가"만 정한다.
      실제 동작(Edge 세션 닫기, 감시기 세대 교체, 센서 세대 시작)은 central_net이 이 모듈이 돌려준 동작 목록대로 실행한다.
바꾸지 않는 것: 20 ms 한도, 오차 계산식, 래치 조건, 표본 처리(sync_monitor.py·filters.py는 손대지 않는다). 이 모듈은 래치를 **푸는 절차**
      하나만 더한다. 복구가 끝나도 주행 권한은 없다(Edge 세션 닫힘, arm 없음). 이동하려면 사람이 새로 arm하고 새 임무를 줘야 한다.
왜 별도 모듈인가: central_net은 ROS 노드라 단위 시험이 어렵다. 판단을 여기에 모아 두면 전제 조건 하나하나를 ROS 없이 시험할 수 있다.

용어
  래치(latch)   : 한 번 실패하면 원인이 사라져도 스스로 풀리지 않는 차단.
  세대(generation): 감시기의 실행 식별자(central_session_id). 바꾸면 옛 표본·프로브·대기 요청이 전부 무효가 된다.
  전제(precondition): 복구 요청을 받아들이기 위해 모두 참이어야 하는 조건. 하나라도 거짓이면 거부하고 래치를 그대로 둔다.
단위: 시간 now [s](단조 시계), *_ns [ns].
"""
from __future__ import annotations

import secrets
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Tuple

CLOCK_LIMIT_NS = 20_000_000      # sync_monitor.CLOCK_LIMIT_NS와 같은 값(시험에서 일치를 확인한다). 여기서 판정에 쓰지 않고 '구간이 한도에 걸쳤는가'만 본다

# 복구할 수 있는 래치 사유(허용 목록). 여기에 없는 사유는 전부 '재시작만'이다.
# 넣은 기준: "시계가 맞는지 증명하지 못했다"는 사유만. "시계·신원이 바뀌었다는 증거"(step, suspend, boot·세션·NTP 원천 변경, 인증·결속 실패)는 넣지 않는다.
ELIGIBLE_REASONS = frozenset((
    'CLOCK_OFFSET_EXCEEDS_LIMIT', 'CLOCK_PROBE_EXPIRED', 'EDGE_HEALTH_EXPIRED', 'CENTRAL_HEALTH_EXPIRED', 'SYNC_MONITOR_EXPIRED',
    'CENTRAL_REF_TIME_STALE', 'EDGE_REF_TIME_STALE', 'CENTRAL_CHRONYD_UNRESPONSIVE', 'EDGE_CHRONYD_UNRESPONSIVE',
    'CENTRAL_CLOCK_UNSYNCED', 'EDGE_CLOCK_UNSYNCED'))

# 사용자 승인값(2026-11-30). 이보다 느슨한 설정은 실차 프로파일에서 시작을 거부한다(weaker_than_approved).
APPROVED = {'n_ok': 20, 'ok_span_s': 10.0, 'gap_s': 60.0, 'max_per_run': 3}

IDLE, CLOSING, WAIT_OK = 'IDLE', 'CLOSING', 'WAIT_OK'
# 복구 요청·진행 중에 허용하는 Edge Gate 상태. DRIVING = 무장된 세션(승인 없으면 0 속도만 받는다). 시간초과 정지·래치·모름은 제외.
EDGE_STATES_OK = ('BOOT_STOPPED', 'SESSION_PENDING', 'ARMED', 'DRIVING')
# 목표 게이트가 요청에 붙여 보내는 확인서(attest)에서 맵핑이 이 상태일 때만 받는다(RUNNING·정지 요청 중은 거부).
MAPPING_QUIET = ('IDLE', 'PAUSED', 'STOPPED')


@dataclass
class RecoveryConfig:
    enabled: bool = False            # False면 모든 요청을 거부한다(기능을 켜지 않은 실행은 이전과 같다)
    n_ok: int = 20                   # 요청 직전 연속 정상 프로브 수(프로브 주기 0.5 s → 10 s)
    ok_span_s: float = 10.0          # 그 연속 정상이 이어진 최소 시간
    gap_s: float = 60.0              # 직전 복구 시도(성공·실패 모두)가 끝난 뒤 다음 요청까지의 최소 간격
    # 재시도 상한 셋. 0 = 그 상한을 쓰지 않음. 기본은 '실행 누적 3'만 쓴다(승인된 초기값). 시간 창·연속 실패 상한은 비교 시험용으로 분리해 둔다.
    max_per_run: int = 3             # 이 Central 실행 동안 받아들이는 복구 시도 수
    window_s: float = 0.0            # 시간 창 길이
    max_in_window: int = 0           # 그 창 안에서 받아들이는 시도 수
    max_consecutive_fail: int = 0    # 연속 실패(복구 실패 + 복구 뒤 refault_window_s 안의 재장애) 허용 수
    refault_window_s: float = 60.0   # 복구 성공 뒤 이 시간 안에 다시 래치되면 '반복 장애'로 센다
    t_close_s: float = 4.0           # Edge 세션 종료 확인 시한(결속기의 종료 확인 3 s + 여유)
    t_rec_s: float = 10.0            # 새 세대가 정상에 도달해야 하는 시한
    quiet_twist_s: float = 2.0       # 요청 전 이 시간 동안 0이 아닌 속도 명령이 없어야 한다
    stationary_s: float = 2.0        # 요청 전 로봇이 이 시간 이상 멈춰 있어야 한다(오도메트리 기준, 게이트 확인서)
    hb_max_age_s: float = 0.5        # Edge 하트비트 신선도


def weaker_than_approved(cfg: RecoveryConfig) -> List[str]:
    """승인값보다 느슨한 항목 목록. 연속 정상·간격은 **줄이면** 초과 표본을 건너뛰는 효과가 나므로 약화다.
    실행 누적 상한을 끄거나(0) 늘리는 것도 약화다. 시험 프로파일에서만 허용한다(호출자가 판단)."""
    bad = []
    if cfg.n_ok < APPROVED['n_ok']:
        bad.append('n_ok<%d' % APPROVED['n_ok'])
    if cfg.ok_span_s < APPROVED['ok_span_s']:
        bad.append('ok_span_s<%g' % APPROVED['ok_span_s'])
    if cfg.gap_s < APPROVED['gap_s']:
        bad.append('gap_s<%g' % APPROVED['gap_s'])
    if cfg.max_per_run <= 0 or cfg.max_per_run > APPROVED['max_per_run']:
        bad.append('max_per_run not in 1..%d' % APPROVED['max_per_run'])
    return bad


class StabilityTracker:
    """감시기 자체 판정(최신 프로브 하나, 기존 식)이 얼마나 이어서 정상이었는지 센다.

    왜 소비 측 판정이 아니라 감시기 판정인가: 소비 측(ClockGate)은 래치돼 있어 계속 실패만 낸다. 감시기는 래치와 무관하게 매 주기
    같은 식으로 평가하므로(증거 경로 장애가 아닌 한), 그 결과가 '지금 링크·시계가 다시 안정됐는가'의 근거다.
    세는 단위는 **새 프로브**다(같은 프로브로 여러 번 평가한 것을 여러 번 세지 않는다). 정상이 아닌 평가가 하나라도 나오면 0으로 돌아간다.
    """

    def __init__(self):
        self.count = 0
        self.since: Optional[float] = None
        self._status_seq = None
        self._probe_seq = None
        self._session = None

    def reset(self):
        self.count, self.since, self._probe_seq = 0, None, None

    def feed(self, status: Optional[Dict[str, Any]], now: float) -> None:
        if not isinstance(status, dict):
            return
        seq, sid = status.get('seq'), status.get('central_session_id')
        if sid != self._session:                 # 세대가 바뀌면 처음부터 다시 센다
            self._session, self._status_seq = sid, None
            self.reset()
        if type(seq) is not int or (self._status_seq is not None and seq <= self._status_seq):
            return                               # 같은 상태를 다시 읽은 것
        self._status_seq = seq
        if status.get('ok') is not True or status.get('latched_fault'):
            self.reset()
            return
        probe = status.get('probe_seq')
        if type(probe) is int and probe != self._probe_seq:
            self._probe_seq = probe
            self.count += 1
            if self.since is None:
                self.since = now

    def span(self, now: float) -> float:
        return 0.0 if self.since is None else max(0.0, now - self.since)

    def stable(self, cfg: RecoveryConfig, now: float) -> bool:
        return self.count >= cfg.n_ok and self.span(now) >= cfg.ok_span_s


def proven_out_of_limit(status: Optional[Dict[str, Any]]) -> bool:
    """감시기 상태의 오프셋 구간 [lo, hi] 전체가 ±20 ms 밖인가(= 실제로 어긋났다는 증거). 구간 값이 없으면 False(모름)."""
    st = status or {}
    lo, hi = st.get('bound_lo_ns'), st.get('bound_hi_ns')
    return type(lo) is int and type(hi) is int and (lo > CLOCK_LIMIT_NS or hi < -CLOCK_LIMIT_NS)


def reason_eligible(reason: Optional[str], latch_status: Optional[Dict[str, Any]]) -> Optional[str]:
    """래치 사유가 복구 대상이면 None, 아니면 거부 코드.

    CLOCK_OFFSET_EXCEEDS_LIMIT은 한 가지를 더 본다: 래치 시점의 오프셋 구간 [lo, hi]가 ±20 ms와 **겹쳐야** 한다.
      겹침  = 실제 오차가 한도 안일 수도 있다(증명 실패) → 복구 대상.
      안 겹침 = 구간 전체가 한도 밖 = 실제로 어긋났다는 증거 → 재시작만.
    구간 값을 모르면(없음) 닫히는 쪽으로 거부한다.
    """
    if reason not in ELIGIBLE_REASONS:
        return 'RECOVER_REASON_NOT_ELIGIBLE'
    if reason == 'CLOCK_OFFSET_EXCEEDS_LIMIT':
        st = latch_status or {}
        lo, hi = st.get('bound_lo_ns'), st.get('bound_hi_ns')
        if type(lo) is not int or type(hi) is not int:
            return 'RECOVER_LATCH_BOUNDS_UNKNOWN'
        if lo > CLOCK_LIMIT_NS or hi < -CLOCK_LIMIT_NS:
            return 'RECOVER_OFFSET_PROVEN_OUT_OF_LIMIT'
    return None


def attest_problem(attest: Any, cfg: RecoveryConfig) -> Optional[str]:
    """목표 게이트가 요청에 붙인 확인서 검사. 게이트만 아는 것(목표·arm·Nav2 action·탐색기)을 여기서 한 번 더 확인한다.

    항목이 빠졌거나 형식이 다르면 '확인되지 않음'으로 보고 거부한다(값이 없다고 통과시키지 않는다).
    취소는 '요청을 보냈다'가 아니라 **Nav2가 종료를 알려 왔다**를 본다: gate_state가 IDLE(취소 중·취소 미확인이 아님)이고
    Nav2 상태 토픽의 진행 중 목표 수(nav_active)가 0이어야 한다.
    """
    if not isinstance(attest, dict):
        return 'GATE_ATTEST_MISSING'
    checks = (
        ('gate_state', lambda v: v == 'IDLE'),                    # 진행 목표 없음, 취소 중 아님, 취소 미확인 아님
        ('armed', lambda v: v is False),
        ('arm_pending', lambda v: v is False),
        ('drive_authority', lambda v: v is False),
        ('mapping', lambda v: v in MAPPING_QUIET),
        ('nav_active', lambda v: type(v) is int and v == 0),      # Nav2 action 서버가 상태 토픽으로 알린 진행 중 목표 수
        # 게이트가 보낸 Nav2 목표 중 **종료 결과를 아직 받지 못한** 것의 수. 취소 '요청 수락'만으로는 줄지 않고 결과가 와야 준다.
        ('nav_own_open', lambda v: type(v) is int and v == 0),
        ('foreign', lambda v: type(v) is int and v == 0),         # 게이트가 보내지 않은 Nav2 목표
        ('frontier_pending', lambda v: type(v) is int and v == 0),   # 게이트가 붙들고 있는 옛 Frontier action 수
        ('stationary_s', lambda v: _num(v) and v >= cfg.stationary_s),
        ('odom_age_s', lambda v: _num(v) and 0 <= v <= 1.0),
    )
    for key, good in checks:
        if key not in attest or not good(attest[key]):
            return 'GATE_ATTEST_' + key.upper()
    ex = attest.get('explore')
    if not isinstance(ex, dict) or type(ex.get('present')) is not bool:
        return 'GATE_ATTEST_EXPLORE'
    if ex['present'] and not (ex.get('restarted') is True and type(ex.get('pid')) is int and type(ex.get('restarts')) is int):
        return 'GATE_ATTEST_EXPLORE_NOT_RESTARTED'               # 탐색기가 있으면 이번 요청을 위해 다시 시작됐어야 한다
    return None


def _num(v) -> bool:
    return type(v) in (int, float) and v == v and abs(v) != float('inf')


class RecoveryController:
    """복구 절차의 상태기계. central_net이 주기마다 view(지금 상태 값 묶음)를 주고, 돌려받은 동작을 실행한다.

    view에 들어오는 것(모두 central_net이 직접 가진 값)
      latched(소비 측 래치 사유 또는 None), gate_ok, path_fault(증거 경로·결속 장애), monitor_latched(감시기 자체 래치),
      sensor_block, ipc_connected, monitor_status(감시기 최신 상태), edge_clock(감시기가 보는 Edge 보고기의 (boot, session, ref_id) 또는 None),
      binder(결속기 snapshot), nonzero_twist_t(마지막으로 0이 아닌 속도 명령을 받은 단조 시각, 없었으면 None),
      latch_status(래치 순간의 감시기 상태), gate_reason, guard_ready(센서 관문이 새 세대를 시작할 수 있는가: Edge 부팅 ID를 안다)
    돌려주는 동작
      ('close', request_id)        Edge 세션을 정상 종료하라(이미 닫혀 있으면 central_net이 그대로 둔다)
      ('reset', new_session_id)    감시기·소비 측 감시를 새 세대로 바꿔라
      ('finish', record)           새 세대가 정상에 도달했다. 센서 세대를 새로 시작하라. **성공했을 때만** record를 완료 사건으로 남겨라
      ('fail', code, relatch)      복구 실패. relatch가 문자열이면 그 사유로 다시 래치하라(이미 래치돼 있으면 그대로)
      ('event', dict)              기록
    """

    def __init__(self, cfg: Optional[RecoveryConfig] = None):
        self.cfg = cfg or RecoveryConfig()
        self.state = IDLE
        self.stability = StabilityTracker()
        self.seq = 0                              # 성공·실패와 무관하게 '세대를 바꾼' 횟수(central_local에 알리는 순번)
        self.session: Optional[str] = None        # 마지막으로 발급한 감시기 세션 ID
        self.attempt: Optional[Dict[str, Any]] = None
        self.latch: Optional[Dict[str, Any]] = None      # 지금 래치의 기록(사유, 그때 감시기 상태, Edge 신원)
        self.starts: List[float] = []             # 받아들인 시도의 시작 시각
        self.last_end: Optional[float] = None     # 마지막 시도가 끝난 시각
        self.last_success: Optional[float] = None
        self.consecutive_fail = 0
        self.exhausted: Optional[str] = None      # 영구 소진 사유(실행 누적·연속 실패). 재시작 전에는 풀리지 않는다
        self.seen_requests: set = set()
        # 구분해서 세는 것: 요청, 거부(코드별), 시작, 성공, 실패(코드별), 래치 발생, 복구 뒤 재장애, 소진
        self.counters: Dict[str, int] = {'requests': 0, 'rejected': 0, 'started': 0, 'succeeded': 0, 'failed': 0, 'latches': 0,
                                         'refault_after_recover': 0}
        self.reject_codes: Dict[str, int] = {}
        self.fail_codes: Dict[str, int] = {}
        self.last_result: Optional[Dict[str, Any]] = None

    # ---- 관찰 ----
    @property
    def recovering(self) -> bool:
        return self.state != IDLE

    def observe(self, now: float, view: Dict[str, Any]) -> List[Tuple]:
        """매 주기: 안정 계수 갱신과 새 래치 기록. 복구 중이 아니어도 부른다."""
        self.stability.feed(view.get('monitor_status'), now)
        actions: List[Tuple] = []
        reason = view.get('latched')
        if reason and self.latch is None:
            self.counters['latches'] += 1
            refault = self.last_success is not None and now - self.last_success <= self.cfg.refault_window_s
            if refault:                                    # 복구 뒤 곧 다시 장애: 숨기지 않고 따로 센다. 연속 실패에도 넣는다
                self.counters['refault_after_recover'] += 1
                self.consecutive_fail += 1
            self.latch = {'reason': str(reason), 't': now, 'status': view.get('latch_status'), 'edge_clock': view.get('edge_clock'),
                          'edge_boot': (view.get('binder') or {}).get('edge_boot_id')}
            actions.append(('event', {'type': 'clock_latch_recorded', 'reason': str(reason), 'refault_after_recover': refault,
                                      'since_last_success_s': None if self.last_success is None else round(now - self.last_success, 3),
                                      'counters': dict(self.counters)}))
            actions += self._check_exhaustion(now)
        elif reason and self.state == IDLE and self.latch['reason'] != reason:
            # 복구 실패 뒤 다른 사유로 래치돼 있다: 다음 요청의 적격 판단이 지금 사유·그때 상태를 보게 맞춘다
            self.latch = {**self.latch, 'reason': str(reason), 'status': view.get('latch_status')}
        # [검토 반영] 래치돼 있는 동안(복구 시도·실패 뒤 포함) 감시기가 '구간 전체가 한도 밖'을 **한 번이라도** 보이면, 그 래치는
        # 재시작 전용이 된다. 첫 래치 순간의 구간만 보면, 그 뒤에 실제 어긋남이 관측되고도 나중에 10 s 안정되면 복구가 열리기 때문이다.
        if self.latch is not None and not self.latch.get('proven_out') and (
                proven_out_of_limit(view.get('monitor_status')) or proven_out_of_limit(view.get('latch_status'))):
            self.latch['proven_out'] = True
            actions.append(('event', {'type': 'clock_latch_proven_out_of_limit', 'reason': self.latch['reason']}))
        return actions

    def finish_failed(self, now: float, code: str) -> List[Tuple]:
        """[검토 반영] 'finish' 동작(센서 새 세대 시작)을 central_net이 실행하다 실패했을 때 부른다. 방금 성공으로 적은 것을 실패로
        고친다(성공 계수·마지막 성공 시각을 되돌리고 실패로 센다). 호출자는 이미 다시 래치했다."""
        if self.last_result is None or self.last_result.get('outcome') != 'SUCCEEDED':
            return []
        rid = self.last_result['request']
        self.counters['succeeded'] -= 1
        self.counters['failed'] += 1
        self.fail_codes[code] = self.fail_codes.get(code, 0) + 1
        self.consecutive_fail += 1
        self.last_success = None
        self.last_end = now
        self.last_result = {'request': rid, 'outcome': 'FAILED', 'code': code, 't': now}
        return [('event', {'type': 'clock_recover_failed', 'request': rid, 'code': code, 'relatch': code, 'after_s': 0.0,
                           'attempt': len(self.starts), 'counters': dict(self.counters)})] + self._check_exhaustion(now)

    def abort(self, now: float, code: str) -> List[Tuple]:
        """central_net이 동작을 실행하다 실패했을 때(세션 종료 시작 거부, 감시기 세대 교체 거부) 복구를 실패로 끝낸다."""
        return self._fail(now, code) if self.state != IDLE else []

    def _check_exhaustion(self, now: float) -> List[Tuple]:
        if self.exhausted is not None:
            return []
        c = self.cfg
        if c.max_per_run and len(self.starts) >= c.max_per_run:
            self.exhausted = 'RUN_LIMIT'
        elif c.max_consecutive_fail and self.consecutive_fail >= c.max_consecutive_fail:
            self.exhausted = 'CONSECUTIVE_FAIL_LIMIT'
        if self.exhausted is None:
            return []
        return [('event', {'type': 'clock_recover_exhausted', 'code': self.exhausted, 'attempts': len(self.starts),
                           'consecutive_fail': self.consecutive_fail, 'since_first_attempt_s':
                           round(now - self.starts[0], 3) if self.starts else None})]

    def rate_problem(self, now: float) -> Optional[str]:
        c = self.cfg
        if self.exhausted is not None:
            return 'RECOVER_RATE_LIMITED:' + self.exhausted
        if c.max_per_run and len(self.starts) >= c.max_per_run:
            return 'RECOVER_RATE_LIMITED:RUN_LIMIT'
        if c.max_consecutive_fail and self.consecutive_fail >= c.max_consecutive_fail:
            return 'RECOVER_RATE_LIMITED:CONSECUTIVE_FAIL_LIMIT'
        if c.max_in_window and c.window_s > 0 and sum(1 for t in self.starts if now - t < c.window_s) >= c.max_in_window:
            return 'RECOVER_RATE_LIMITED:WINDOW_LIMIT'
        if self.last_end is not None and now - self.last_end < c.gap_s:
            return 'RECOVER_RATE_LIMITED:GAP'
        return None

    # ---- 요청 ----
    def precondition_problem(self, now: float, req: Dict[str, Any], view: Dict[str, Any]) -> Optional[str]:
        """모든 전제를 순서대로 본다. 첫 번째로 어긴 것의 코드를 돌려준다(None = 모두 충족)."""
        c = self.cfg
        if not c.enabled:
            return 'RECOVER_DISABLED'
        if self.state != IDLE:
            return 'RECOVER_IN_PROGRESS'
        rid = req.get('request')
        if not isinstance(rid, str) or not (8 <= len(rid) <= 32):
            return 'RECOVER_BAD_REQUEST_ID'
        if rid in self.seen_requests:                              # 한 번 쓴 요청 ID는 다시 받지 않는다(재전송·재생)
            return 'RECOVER_REQUEST_REPLAYED'
        reason = view.get('latched')
        if not reason or self.latch is None:
            return 'RECOVER_NOT_LATCHED'
        if req.get('reason') != reason:                            # 운영자가 본 사유와 지금 사유가 다르면 받지 않는다
            return 'RECOVER_REASON_MISMATCH'
        # 증거 경로·신원·센서 발행자 문제는 복구 대상이 아니다
        for key, code in (('path_fault', 'RECOVER_PATH_FAULT'), ('monitor_latched', 'RECOVER_MONITOR_LATCHED'),
                          ('sensor_block', 'RECOVER_SENSOR_BLOCK')):
            if view.get(key):
                return code
        if view.get('ipc_connected') is not True:
            return 'RECOVER_IPC_DOWN'
        if self.latch.get('proven_out'):                           # 래치 중 실제 한도 초과가 관측됐다 → 재시작만
            return 'RECOVER_OFFSET_PROVEN_OUT_OF_LIMIT'
        problem = reason_eligible(reason, self.latch.get('status'))
        if problem:
            return problem
        problem = self.rate_problem(now)
        if problem:
            return problem
        b = view.get('binder') or {}
        if b.get('active_authorization_id'):
            return 'RECOVER_AUTHORIZATION_ACTIVE'
        if b.get('binder_state') in ('APPROVING', 'ACTIVE', 'CLOSING') or b.get('cleanup') is not None:
            return 'RECOVER_BINDER_BUSY:%s' % b.get('binder_state')
        age = b.get('edge_heartbeat_age_s')
        if not _num(age) or not 0 <= age < c.hb_max_age_s:
            return 'RECOVER_EDGE_LINK_DOWN'
        # [격리 시험 e1b 반영] Edge Gate의 'DRIVING'은 '움직이는 중'이 아니라 **무장된 세션이 명령을 받는 상태**다(승인이 없어 0 속도만
        # 받는 동안에도 DRIVING — edge_gate_core의 State, 실행 기록으로 확인). 래치 뒤의 보통 상태가 이것이므로 거부 사유가 아니다.
        # 실제로 움직일 수 있는지는 Edge 승인 여부(바로 아래), Central의 authorization 없음(위), 0이 아닌 속도 명령 없음(아래)으로 본다.
        # 여기서 거부하는 것은 LIMO에서 직접 풀어야 하는 정지(시간초과 정지·래치)와 상태를 모르는 경우다.
        if b.get('edge_state') not in EDGE_STATES_OK:
            return 'RECOVER_EDGE_STATE:%s' % b.get('edge_state')
        if b.get('edge_approved'):
            return 'RECOVER_EDGE_APPROVAL_ACTIVE'
        if b.get('edge_boot_id') != self.latch.get('edge_boot') or b.get('edge_boot_id') is None:
            return 'RECOVER_EDGE_BOOT_CHANGED'                     # Edge가 재부팅했으면 Fence가 회복 불가 → 재시작
        t = view.get('nonzero_twist_t')                            # 마지막으로 0이 아닌 속도 명령을 받은 시각(없었으면 None)
        if t is not None and (not _num(t) or now - t < c.quiet_twist_s):
            return 'RECOVER_TWIST_NOT_QUIET'                       # Nav2가 아직 속도를 내고 있다 = 이전 임무가 끝나지 않았다
        if view.get('edge_clock') is None:
            return 'RECOVER_EDGE_CLOCK_UNKNOWN'
        if not self.stability.stable(c, now):
            return 'RECOVER_NOT_STABLE:%d/%d:%.1f/%.1fs' % (self.stability.count, c.n_ok, self.stability.span(now), c.ok_span_s)
        return attest_problem(req.get('attest'), c)

    def request(self, now: float, req: Dict[str, Any], view: Dict[str, Any]) -> List[Tuple]:
        self.counters['requests'] += 1
        rid = str(req.get('request'))[:32]
        problem = self.precondition_problem(now, req, view)
        if problem is not None:
            self.counters['rejected'] += 1
            key = problem.split(':')[0]
            self.reject_codes[key] = self.reject_codes.get(key, 0) + 1
            self.last_result = {'request': rid, 'outcome': 'REJECTED', 'code': problem, 't': now}
            return [('event', {'type': 'clock_recover_rejected', 'request': rid, 'code': problem, 'latched': view.get('latched'),
                               'counters': dict(self.counters)})]
        self.seen_requests.add(rid)
        self.counters['started'] += 1
        self.starts.append(now)
        b = view.get('binder') or {}
        self.attempt = {'request': rid, 'reason': self.latch['reason'], 't0': now, 'deadline': now + self.cfg.t_close_s,
                        'edge_clock': view.get('edge_clock'), 'edge_boot': b.get('edge_boot_id'),
                        'close_sent': False, 'already_closed': False}
        self.state = CLOSING
        return [('event', {'type': 'clock_recover_begin', 'request': rid, 'reason': self.latch['reason'],
                           'attempt': len(self.starts), 'stable_probes': self.stability.count,
                           'stable_span_s': round(self.stability.span(now), 2), 'attest': req.get('attest'),
                           'counters': dict(self.counters)}),
                ('close', rid)]

    def on_close_started(self, result: str) -> None:
        """central_net이 결속기에 종료를 요청한 결과. ALREADY_CLOSED면 하트비트로 닫힘만 확인하면 된다."""
        if self.attempt is not None:
            self.attempt['close_sent'] = True
            self.attempt['close_start'] = result
            self.attempt['already_closed'] = result in ('ALREADY_CLOSED', 'WITHDRAWN')

    # ---- 주기 ----
    def _abort_code(self, view: Dict[str, Any]) -> Optional[str]:
        """복구 중 어느 단계에서든 즉시 중단하는 조건(복구 중 재장애)."""
        a = self.attempt
        for key, code in (('path_fault', 'PATH_FAULT'), ('monitor_latched', 'MONITOR_LATCHED'), ('sensor_block', 'SENSOR_BLOCK')):
            if view.get(key):
                return 'RECOVER_ABORT_%s:%s' % (code, str(view[key])[:60])
        if view.get('ipc_connected') is not True:
            return 'RECOVER_ABORT_IPC_DOWN'
        b = view.get('binder') or {}
        if b.get('edge_boot_id') != a['edge_boot']:
            return 'RECOVER_ABORT_EDGE_BOOT_CHANGED'
        if b.get('active_authorization_id') or b.get('binder_state') in ('APPROVING', 'ACTIVE'):
            return 'RECOVER_ABORT_AUTHORIZATION_APPEARED'
        # [검토 반영] Edge 하트비트가 끊기거나 Edge가 주행·시간초과 정지·래치 상태가 되면 어느 단계에서든 중단한다
        # (링크가 끊긴 채 '성공'으로 끝나지 않게). 세션 없음·대기·무장(BOOT_STOPPED·SESSION_PENDING·ARMED·DRIVING)만 허용한다.
        age = b.get('edge_heartbeat_age_s')
        if not _num(age) or not 0 <= age < self.cfg.hb_max_age_s:
            return 'RECOVER_ABORT_EDGE_LINK_DOWN'
        if b.get('edge_state') not in EDGE_STATES_OK:
            return 'RECOVER_ABORT_EDGE_STATE:%s' % b.get('edge_state')
        if b.get('edge_approved'):                                 # 복구 중에 Edge 승인이 살아났다 = 누군가 주행 권한을 만들었다
            return 'RECOVER_ABORT_EDGE_APPROVAL_APPEARED'
        t = view.get('nonzero_twist_t')
        if _num(t) and t > a['t0']:
            # 요청 뒤에 0이 아닌 속도 명령이 새로 들어왔다 = 무언가가 아직 주행을 만들고 있다
            return 'RECOVER_ABORT_TWIST_APPEARED'
        return None

    def tick(self, now: float, view: Dict[str, Any]) -> List[Tuple]:
        if self.state == IDLE:
            return []
        a, b = self.attempt, view.get('binder') or {}
        code = self._abort_code(view)
        if code:
            return self._fail(now, code)
        if self.state == CLOSING:
            st = view.get('monitor_status') or {}
            if st.get('ok') is not True:                           # 닫는 동안 감시기 판정이 다시 나빠졌다
                return self._fail(now, 'RECOVER_ABORT_NOT_STABLE:%s' % st.get('reason'))
            last = b.get('last_close') or {}
            if not a['already_closed'] and last.get('request') == a['request'] and last.get('result') != 'CONFIRMED':
                return self._fail(now, 'RECOVER_EDGE_CLOSE_%s' % last.get('result'))
            age = b.get('edge_heartbeat_age_s')
            closed = (a['close_sent'] and b.get('binder_state') == 'HOLD' and b.get('cleanup') is None
                      and b.get('edge_state') == 'BOOT_STOPPED' and b.get('edge_approved') is False
                      and _num(age) and 0 <= age < self.cfg.hb_max_age_s
                      and (a['already_closed'] or (last.get('request') == a['request'] and last.get('result') == 'CONFIRMED')))
            if closed:
                # Edge가 세션을 닫았음을 하트비트로 확인했다(응답 문자열이 아니라 상태로 확인). 이제 감시 세대를 바꾼다.
                self.seq += 1
                self.session = secrets.token_hex(8)
                self.state = WAIT_OK
                a['deadline'] = now + self.cfg.t_rec_s
                a['closed_after_s'] = round(now - a['t0'], 3)
                return [('event', {'type': 'clock_recover_edge_closed', 'request': a['request'], 'after_s': a['closed_after_s'],
                                   'already_closed': a['already_closed'], 'edge_fault_epoch': b.get('edge_fault_epoch')}),
                        ('reset', self.session)]
            if now > a['deadline']:
                return self._fail(now, 'RECOVER_EDGE_CLOSE_TIMEOUT:%s:%s' % (b.get('binder_state'), b.get('edge_state')))
            return []
        # WAIT_OK: 새 세대가 처음부터(표본 0) 다시 정상에 도달하기를 기다린다
        if b.get('binder_state') != 'HOLD':
            return self._fail(now, 'RECOVER_ABORT_SESSION_OPENED:%s' % b.get('binder_state'))   # 복구 중에는 세션이 열리면 안 된다
        if view.get('latched'):                                    # 새 세대에서 다시 래치(복구 중 재장애): 그 사유를 그대로 둔다
            return self._fail(now, 'RECOVER_RELATCHED:%s' % view['latched'], relatch=str(view['latched']))
        ec = view.get('edge_clock')
        if ec is not None and ec != a['edge_clock']:
            # 새 세대의 첫 Edge 표본이 이전과 다른 부팅·보고기 실행·NTP 원천을 가리킨다. 세대 교체가 이 변화를 가려서는 안 된다 → 재시작만.
            return self._fail(now, 'RECOVER_EDGE_CLOCK_IDENTITY_CHANGED', relatch='CLOCK_RECOVER_EDGE_IDENTITY_CHANGED')
        if view.get('gate_ok') is True and ec is not None and view.get('guard_ready') is True:
            self.counters['succeeded'] += 1
            self.consecutive_fail = 0
            self.last_success = self.last_end = now
            rec = {'type': 'clock_recover_done', 'request': a['request'], 'reason': a['reason'], 'recover_seq': self.seq,
                   'session': self.session, 'total_s': round(now - a['t0'], 3), 'attempt': len(self.starts),
                   'counters': dict(self.counters)}
            self.last_result = {'request': a['request'], 'outcome': 'SUCCEEDED', 'code': 'OK', 't': now}
            self.state, self.attempt, self.latch = IDLE, None, None
            # [재검토 R1] 완료 사건(clock_recover_done)은 여기서 내지 않는다. central_net이 'finish'(센서 새 세대 시작)를 실제로 해낸
            # 뒤에 rec를 사건으로 남긴다. 여기서 함께 내면, finish가 실패했을 때 '실패' 뒤에 '성공' 사건이 기록에 남는다.
            return [('finish', rec)]
        if now > a['deadline']:
            return self._fail(now, 'RECOVER_T_REC_TIMEOUT:%s' % (view.get('gate_reason') or ''))
        return []

    def _fail(self, now: float, code: str, relatch: Optional[str] = None) -> List[Tuple]:
        a = self.attempt
        self.counters['failed'] += 1
        key = code.split(':')[0]
        self.fail_codes[key] = self.fail_codes.get(key, 0) + 1
        self.consecutive_fail += 1
        self.last_end = now
        self.last_result = {'request': a['request'], 'outcome': 'FAILED', 'code': code, 't': now}
        self.state, self.attempt = IDLE, None
        # 실패해도 이미 한 폐기(Edge 세션 닫힘, 세대 교체)는 되돌리지 않는다 — 모두 정지 방향이다. 래치만 다시 건다.
        relatch = relatch or a['reason']
        if self.latch is not None and relatch != self.latch['reason']:
            self.latch = {**self.latch, 'reason': relatch}
        actions = [('fail', code, relatch),
                   ('event', {'type': 'clock_recover_failed', 'request': a['request'], 'code': code, 'relatch': relatch,
                              'after_s': round(now - a['t0'], 3), 'attempt': len(self.starts), 'counters': dict(self.counters)})]
        return actions + self._check_exhaustion(now)

    def snapshot(self, now: float) -> Dict[str, Any]:
        """NET_STATUS·기록용. central_local은 recover_seq·session을 보고 자기 감시를 새 세대로 바꾼다."""
        return {'enabled': self.cfg.enabled, 'state': self.state, 'recover_seq': self.seq, 'session': self.session,
                'stable_probes': self.stability.count, 'stable_span_s': round(self.stability.span(now), 2),
                'need': {'n_ok': self.cfg.n_ok, 'ok_span_s': self.cfg.ok_span_s},
                'attempts': len(self.starts), 'limits': {'max_per_run': self.cfg.max_per_run, 'window_s': self.cfg.window_s,
                                                          'max_in_window': self.cfg.max_in_window,
                                                          'max_consecutive_fail': self.cfg.max_consecutive_fail, 'gap_s': self.cfg.gap_s},
                'consecutive_fail': self.consecutive_fail, 'exhausted': self.exhausted, 'rate_problem': self.rate_problem(now),
                'counters': dict(self.counters), 'reject_codes': dict(self.reject_codes), 'fail_codes': dict(self.fail_codes),
                'last_result': self.last_result}
