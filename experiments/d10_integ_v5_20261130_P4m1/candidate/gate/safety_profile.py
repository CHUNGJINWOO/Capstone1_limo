"""SP1 안전 프로파일 — "어떤 증거가 있어야 Central이 주행을 승인·유지할 수 있는가"를 코드 상수로 정한다(ROS 없음).

왜: 이전 후보는 require_safety_status·clock_sync·supervision이 서로 독립인 실행 옵션(기본 false)이라, 옵션을 빠뜨리면 안전 증거
    없이도 arm·목표 승인이 열렸다(차단 조건 SP1). 여기서는 필수 항목을 **프로파일 이름 하나**가 정하고, 매개변수로는 뺄 수 없다.
    프로파일을 지정하지 않으면 가장 엄격한 real_drive다(직접 실행한 게이트도 fail-closed).
프로파일(필수 증거)
  development    주행 승인 없음(오프라인·계획 전용)
  real_no_drive  주행 승인 없음(실차 연결 점검용). 증거 상태는 real_drive 기준으로 계산해 보여 준다
  gazebo         sim 시계. Safety Gate 상태 + Edge의 /clock 수신(실차에는 /clock 발행자가 없다)
  mock           벽시계. real_drive와 같은 증거 전부. 단 Edge가 mock이라고 선언하고 합성 chrony를 쓸 수 있다
  real_drive     벽시계. 증거 전부 + Edge 선언 real_drive + 양쪽 실제 chronyc + 최신 1개 추정식(latest)
증거(central_net이 Edge에서 받아 NET_STATUS에 실은 것. 나이[s]는 받은 쪽 단조 시계로 잰다)
  clock            P0-3 시계 판정
  safety           기존 Safety Gate 상태(stall_detector). 필드 이름·규칙은 Agent의 safety_protocol과 같다
  watchdog         기존 Motion Watchdog 상태. MOTION_AUTHORIZED·boot_id·trips
  edge_gate_watch  Edge Command Gate의 실제 매개변수: 하위 Watchdog 상태를 감시하는가(= Central 없이도 서는 독립 정지 경로)
  declared         Edge가 HMAC 서명 시계 보고에 실어 보낸 자기 프로파일·시계 원천
  sim_clock        Edge에서 받은 /clock의 나이
판정 단계: approval=True는 새 arm·새 목표(더 엄격: Safety Gate가 NORMAL이어야 함), False는 이미 승인된 주행의 지속 확인.
한계: 이 검사는 로컬 ROS 그래프를 인증하지 않는다(R-8). Edge 쪽에서 의도적으로 mock이라고 설정한 실차는 구별하지 못한다.
단위: 시간 [s].
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Dict, Optional, Tuple

WATCHDOG_TOPIC = '/fleet/motion_watchdog/status'
SAFETY_INPUT_WRITER = 'fleet_motion_watchdog'
SAFETY_AGE_MAX = 1.0          # 기존 게이트의 safety_age_max와 같음
WATCHDOG_AGE_MAX = 0.6        # Edge Gate의 watchdog_status_timeout_ms(600)와 같음
EDGE_GATE_WATCH_AGE_MAX = 3.0  # 매개변수 조회 주기 1 s의 3배
EDGE_GATE_WATCH_TIMEOUT_MAX_MS = 600
DECLARED_AGE_MAX = 3.0        # 시계 보고 만료(2 s)보다 약간 길게. 시계 판정 자체는 clock 항목이 더 짧게 막는다
SIM_CLOCK_AGE_MAX = 1.0


@dataclass(frozen=True)
class Profile:
    name: str
    drive: bool                  # False면 어떤 증거가 있어도 승인하지 않는다
    sim_time: Optional[bool]     # None = 무관
    required: Tuple[str, ...]
    strict_safety: bool          # Safety Gate의 래치·세대·입력 결속 필드까지 요구
    real_clock: bool             # 양쪽 실제 chronyc + latest 추정식


_FULL = ('clock', 'safety', 'watchdog', 'edge_gate_watch', 'declared')
PROFILES: Dict[str, Profile] = {p.name: p for p in (
    Profile('development', False, None, (), False, False),
    Profile('real_no_drive', False, False, _FULL, True, True),
    Profile('gazebo', True, True, ('safety', 'sim_clock'), False, False),
    Profile('mock', True, False, _FULL, True, False),
    Profile('real_drive', True, False, _FULL, True, True),
)}
DEFAULT_PROFILE = 'real_drive'


def get(name: str) -> Profile:
    """모르는 이름은 오류다(조용히 느슨한 프로파일로 바꾸지 않는다)."""
    if name not in PROFILES:
        raise ValueError('UNKNOWN_SAFETY_PROFILE:%r (가능: %s)' % (name, ','.join(PROFILES)))
    return PROFILES[name]


def resolve_launch(name: str, sim_time: bool, options: Dict[str, str]) -> Tuple['Profile', bool, bool]:
    """launch 인자 검사: (프로파일, 감독 브리지 실행, 시계 감시 실행).

    options의 값은 ''(지정 안 함) / 'true' / 'false'. 프로파일이 필수로 정한 항목에 'false'를 주면, 또는 sim 시계 설정이 프로파일과
    맞지 않으면 ValueError — 조용히 켜 주지 않고 시작을 거부해 잘못된 구성을 드러낸다."""
    profile = get(name)
    if profile.sim_time is not None and profile.sim_time is not bool(sim_time):
        raise ValueError('SAFETY_PROFILE_SIM_MISMATCH: %s는 sim_time=%s 구성에서만 쓴다' % (name, profile.sim_time))
    need = {'supervision': 'watchdog' in profile.required, 'clock_sync': 'clock' in profile.required,
            'require_safety_status': 'safety' in profile.required}
    out = {}
    for key, required in need.items():
        value = options.get(key, '')
        if value not in ('', 'true', 'false'):
            raise ValueError('%s는 true/false만 받는다: %r' % (key, value))
        if required and value == 'false':
            raise ValueError('SAFETY_PROFILE_REQUIRED_OPTION_DISABLED: %s에서는 %s를 끌 수 없다' % (name, key))
        out[key] = required or value == 'true'
    return profile, out['supervision'], out['clock_sync']


def _num(v: Any) -> bool:
    return type(v) in (int, float) and v == v and abs(v) < 1e12


def _count(v: Any) -> bool:
    return type(v) is int and v >= 0


def _ident(v: Any) -> bool:
    return isinstance(v, str) and 0 < len(v) <= 256


def _fresh(d: Any, extra_age: float, limit: float) -> bool:
    """나이 = 증거가 NET_STATUS에 실릴 때의 나이 + 그 상태를 게이트가 받은 뒤 지난 시간. 음수·비수치는 낡음으로 본다."""
    if not isinstance(d, dict) or not _num(d.get('age_s')) or d['age_s'] < 0:
        return False
    return d['age_s'] + extra_age <= limit


def _clock(p, e, age, approval):
    c = e.get('clock')
    if not isinstance(c, dict) or c.get('ok') is not True:
        return 'EDGE_CLOCK_SYNC:%s' % (c.get('reason') if isinstance(c, dict) else 'MISSING')
    return None


def _safety(p, e, age, approval):
    s = e.get('safety')
    if not _fresh(s, age, SAFETY_AGE_MAX):
        return 'EDGE_SAFETY_STATUS_STALE'
    if p.strict_safety and s.get('publishers') != 1:      # 상태 발행자가 둘이면 어느 Gate의 말인지 알 수 없다
        return 'EDGE_SAFETY_STATUS_PUBLISHERS:%s' % s.get('publishers')
    # 승인: NORMAL만. 지속: 기존처럼 STALL_PENDING(1.5 s 판정 중, Gate가 아직 통과시킴)까지. 판정 권한은 Safety Gate에 있다.
    allowed = ('NORMAL',) if (approval and p.strict_safety) else ('NORMAL', 'STALL_PENDING')
    if s.get('state') not in allowed or s.get('cmd_blocked') is not False or s.get('fault_latched') is not False:
        return 'EDGE_SAFETY_BLOCKED:%s' % s.get('state')
    if not p.strict_safety:
        return None
    if s.get('safety_state') != 'NORMAL':
        return 'EDGE_SAFETY_BLOCKED:%s' % s.get('safety_state')
    pending = s.get('fault_epoch_pending')
    if not _ident(s.get('boot_id')) or not _count(s.get('fault_epoch')) or type(pending) is not int or pending != 0 \
            or not _count(s.get('status_seq')):
        return 'EDGE_SAFETY_CONTRACT_INCOMPLETE'
    if s.get('order_ok') is not True:          # boot 변경·epoch 역행·순번 재사용: central_net이 래치한다(Central 재시작 필요)
        return 'EDGE_SAFETY_EVIDENCE_ORDER:%s' % s.get('order_problem')
    if s.get('require_operator_unlatch') is not True or s.get('enable_auto_reverse') is not False:
        return 'EDGE_SAFETY_UNSAFE_CONFIG'
    ci = s.get('cmd_input')
    if not isinstance(ci, dict) or ci.get('allowed') != [SAFETY_INPUT_WRITER] or ci.get('state') != 'BOUND':
        return 'EDGE_SAFETY_INPUT_NOT_BOUND:%s' % (ci.get('state') if isinstance(ci, dict) else 'MISSING')
    if approval:                               # Gate는 정지 중 ICP 저하를 장애로 바꾸지 않고 not_ready로만 알린다
        not_ready = s.get('not_ready')
        if not isinstance(not_ready, list):
            return 'EDGE_SAFETY_CONTRACT_INCOMPLETE'
        if not_ready:
            return 'EDGE_SAFETY_NOT_READY:' + ','.join(str(x) for x in not_ready[:4])
    return None


def _watchdog(p, e, age, approval):
    w = e.get('watchdog')
    if not _fresh(w, age, WATCHDOG_AGE_MAX):
        return 'EDGE_WATCHDOG_STATUS_STALE'
    if w.get('publishers') != 1:
        return 'EDGE_WATCHDOG_STATUS_PUBLISHERS:%s' % w.get('publishers')
    if not _ident(w.get('boot_id')) or not _count(w.get('trips')):
        return 'EDGE_WATCHDOG_CONTRACT_INCOMPLETE'
    if w.get('order_ok') is not True:
        return 'EDGE_WATCHDOG_EVIDENCE_ORDER:%s' % w.get('order_problem')
    if w.get('state') != 'MOTION_AUTHORIZED' or w.get('ready_to_submit') is not True or w.get('shutting_down') is not False:
        return 'EDGE_WATCHDOG_NOT_AUTHORIZED:%s' % w.get('state')
    return None


def _edge_gate_watch(p, e, age, approval):
    g = e.get('edge_gate_watch')
    if not _fresh(g, age, EDGE_GATE_WATCH_AGE_MAX):
        return 'EDGE_GATE_WATCH_UNVERIFIED'
    timeout = g.get('timeout_ms')
    if g.get('topic') != WATCHDOG_TOPIC or type(timeout) is not int or not 0 < timeout <= EDGE_GATE_WATCH_TIMEOUT_MAX_MS:
        return 'EDGE_GATE_NOT_WATCHING_WATCHDOG'
    if str(g.get('edge_boot_id')) != str(e.get('boot_id')):     # 다른(이전) Edge Gate 부팅에서 확인한 값은 쓰지 않는다
        return 'EDGE_GATE_WATCH_OLD_BOOT'
    return None


def _declared(p, e, age, approval):
    d = e.get('declared')
    if not _fresh(d, age, DECLARED_AGE_MAX):
        return 'EDGE_PROFILE_UNDECLARED'
    want = 'real_drive' if p.name == 'real_no_drive' else p.name
    # 연결 점검(real_no_drive)은 Edge가 real_drive·real_no_drive 어느 쪽이라고 선언해도 증거를 보여 준다.
    ok_names = ('real_drive', 'real_no_drive') if p.name == 'real_no_drive' else (want,)
    if d.get('edge_profile') not in ok_names:
        return 'EDGE_PROFILE_MISMATCH:central=%s,edge=%s' % (p.name, d.get('edge_profile'))
    if p.real_clock and (d.get('edge_chrony') != 'chronyc' or d.get('central_chrony') != 'chronyc' or d.get('filter') != 'latest'):
        return 'EDGE_CLOCK_SOURCE_NOT_REAL:edge=%s,central=%s,filter=%s' % (d.get('edge_chrony'), d.get('central_chrony'), d.get('filter'))
    return None


def _sim_clock(p, e, age, approval):
    return None if _fresh(e.get('sim_clock'), age, SIM_CLOCK_AGE_MAX) else 'EDGE_SIM_CLOCK_MISSING'


CHECKS = {'clock': _clock, 'safety': _safety, 'watchdog': _watchdog, 'edge_gate_watch': _edge_gate_watch,
          'declared': _declared, 'sim_clock': _sim_clock}


def evidence_problem(profile: Profile, edge: Dict[str, Any], approval: bool) -> Optional[str]:
    """필수 증거를 정해진 순서로 보고 첫 문제 하나를 돌려준다. None이면 필수 증거가 모두 유효하다."""
    age = edge.get('age_s')
    if not _num(age) or age < 0:
        return 'EDGE_LINK_LOST'
    for name in profile.required:
        problem = CHECKS[name](profile, edge, age, approval)
        if problem:
            return problem
    # 필수가 아니어도 '있는데 나쁜' 시계 판정은 막는다(기존 동작 유지: 증거를 빼는 것과 나쁜 증거를 무시하는 것은 다르다).
    if 'clock' not in profile.required and isinstance(edge.get('clock'), dict):
        return _clock(profile, edge, age, approval)
    return None


def evidence_report(profile: Profile, edge: Optional[Dict[str, Any]]) -> Dict[str, str]:
    """표시용: 항목별 'OK' 또는 차단 코드. 웹이 '꺼짐/정상/차단'을 구분하게 한다(required에 없으면 'NOT_REQUIRED')."""
    out = {}
    for name, check in CHECKS.items():
        if name not in profile.required:
            out[name] = 'NOT_REQUIRED'
        elif not edge or not _num(edge.get('age_s')):
            out[name] = 'EDGE_LINK_LOST'
        else:
            out[name] = check(profile, edge, edge['age_s'], True) or 'OK'
    return out


def generation(edge: Dict[str, Any]) -> Tuple:
    """승인·목표를 묶는 안전 계층의 세대. Watchdog 재시작·trip, Safety Gate 재시작·새 고장 episode, Edge 시계 보고기 교체 시 바뀐다."""
    w = edge.get('watchdog') if isinstance(edge.get('watchdog'), dict) else {}
    s = edge.get('safety') if isinstance(edge.get('safety'), dict) else {}
    d = edge.get('declared') if isinstance(edge.get('declared'), dict) else {}
    return (w.get('boot_id'), w.get('trips'), s.get('boot_id'), s.get('fault_epoch'), d.get('session_id'))
