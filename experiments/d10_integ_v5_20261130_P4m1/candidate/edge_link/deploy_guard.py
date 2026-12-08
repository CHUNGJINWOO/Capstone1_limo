"""D6-HOOK-1 배포 프로파일 시작 검사 — 실차 프로파일에서 시험 전용 기능을 켠 채 프로세스가 시작되지 못하게 한다(fail-closed).

[무엇을 막는가]
  분산 V1에는 Gazebo·가상망 시험을 위해 넣은 '시험 전용' 기능이 있다.
    - --sim-clock          : 시뮬레이터 /clock을 시간 기준으로 삼는다(실차에는 /clock 발행자가 없다).
    - --assume-synced      : 두 호스트 시계가 맞는다고 '가정'한다(같은 PC·가상망 시험 전용). 실제 시간 동기 근거가 사라진다.
    - --allow-synthetic-clock : chrony 대신 JSON 파일로 만든 합성 시계 상태를 읽는다. 고장 주입(D5_TEST_*)도 이 옵션에 묶여 있다.
    - ROS 인자 use_sim_time:=true : 명령줄의 --ros-args로 노드 시계를 시뮬레이션 시계로 바꾼다(위 옵션과 별개의 우회 경로).
    - 환경변수 D5_TEST_*   : 시작 멈춤(D5_TEST_STARTUP_STALL)·사건 지연·철회 누락·시계 멈춤 같은 고장 주입.
    - D5_STARTUP_TIMEOUT_S : 기동 감시 한도. 기본보다 크게 주면 '시작 중 멈춤 → 종료' 안전 동작이 늦어진다.
  이 기능들이 실제 LIMO 배포(real_drive·real_no_drive)에서 켜지면, 시계·센서 근거가 가짜인데도 안전 판정이 '정상'처럼 보일 수 있다.

[원리: 허용 목록 + 기본값은 가장 엄격]
  1) 프로세스마다 --deploy-profile 을 받는다. 값은 게이트의 안전 프로파일 이름과 같다(gate/safety_profile.py).
  2) 인자를 **생략하면 real_drive**로 본다. 시험을 하려면 시험 프로파일을 '명시적으로' 써야 한다
     (생략 = 시험 허용이었던 이전 구조를 뒤집는다. 실수로 빠뜨리면 시험 기능이 막히는 쪽으로 실패한다).
  3) 기능별로 '쓸 수 있는 프로파일'만 적는다(허용 목록). 목록에 없는 조합은 모두 거부한다. 모르는 프로파일 이름도 거부.
  4) 위반이 하나라도 있으면 모든 위반을 한 줄씩 출력하고 종료 코드 78(EX_CONFIG, 기존 central_net의 fail-closed 코드와 같음)로
     **ROS 참가자를 만들기 전에** 끝낸다. 참가자가 생기기 전이므로 어떤 토픽·명령도 나가지 않는다.
  5) 검사를 통과한 프로세스에서만 test_hooks_allowed()가 True가 된다. startup_guard 같은 주입 지점은 이 값을 확인한다.
     검사를 부르지 않은 프로세스(새 진입점 등)는 False — 주입이 꺼진 채로 동작한다.

[한계 — 이 모듈로 막지 못하는 것]
  - 같은 사용자 권한으로 이 파일 자체나 호출부를 고치는 것(코드 무결성은 배포 해시·SHA256SUMS 검사의 몫).
  - Edge C++ 노드(edge_command_gate·Safety Gate)의 시험 옵션: 이 패치 범위 밖. 별도 검토 대상.
  - 다른 프로세스가 실차에서 /clock을 발행하는 것(D3 tf/clock 감시·SROS2 접근 통제의 몫).
  - rollback_lock을 거치지 않는 직접 launch, ApproveDrive 호출자 인증(R-8): 별도 차단 조건으로 남긴다.
단위: 시간 [s].
"""
from __future__ import annotations

import os
import sys
from typing import Dict, Iterable, List, Mapping, Optional, Sequence

# 게이트의 안전 프로파일과 같은 이름을 쓴다(gate/safety_profile.py PROFILES). 이름이 둘로 갈라지면 운영자가 헷갈린다.
REAL_PROFILES = ('real_drive', 'real_no_drive')
TEST_PROFILES = ('development', 'gazebo', 'mock')
KNOWN_PROFILES = REAL_PROFILES + TEST_PROFILES
DEFAULT_PROFILE = 'real_drive'           # 생략 = 가장 엄격한 실차 주행 프로파일

# 기능 → 그 기능을 켤 수 있는 프로파일(허용 목록). 실차 프로파일은 어느 목록에도 없다.
ALLOWED: Dict[str, Sequence[str]] = {
    'sim_clock': ('gazebo', 'development'),                 # Gazebo /clock, Offline Replay
    'assume_synced': ('mock', 'development'),               # 같은 호스트 가상망
    'allow_synthetic_clock': ('mock', 'gazebo', 'development'),
    'ros_use_sim_time': ('gazebo', 'development'),
    'test_env': ('mock', 'gazebo', 'development'),          # D5_TEST_* 고장 주입
    'startup_timeout_extended': ('mock', 'gazebo', 'development'),
}
TEST_ENV_PREFIX = 'D5_TEST_'
STARTUP_TIMEOUT_ENV = 'D5_STARTUP_TIMEOUT_S'
EXIT_CONFIG = 78

_state = {'checked': False, 'profile': None, 'test_hooks': False}


def ros_args_use_sim_time(argv: Iterable[str]) -> bool:
    """--ros-args 뒤의 '-p use_sim_time:=true'(또는 '--param use_sim_time:=true', 노드 한정 'name:use_sim_time:=true')를 찾는다.

    rclpy는 --ros-args 이후의 -p 를 노드 매개변수로 넣는다. 값 비교는 YAML 참값 표기(true/True/yes/on/1)를 모두 참으로 본다."""
    args = list(argv)
    truthy = ('true', 'yes', 'on', '1')
    for i, tok in enumerate(args):
        if tok in ('-p', '--param') and i + 1 < len(args):
            spec = args[i + 1]
        elif tok.startswith('--param='):
            spec = tok.split('=', 1)[1]
        else:
            continue
        if ':=' not in spec:
            continue
        name, value = spec.split(':=', 1)
        if name.split(':')[-1].strip() == 'use_sim_time' and value.strip().lower() in truthy:
            return True
    return False


def problems(profile: Optional[str], features: Mapping[str, bool], environ: Mapping[str, str],
             argv: Iterable[str] = (), startup_default_s: float = 20.0) -> List[str]:
    """위반 목록을 돌려준다(비어 있으면 통과). 부작용 없음 — 단위 시험은 이 함수를 직접 부른다.

    profile: --deploy-profile 값. None·'' 이면 DEFAULT_PROFILE(real_drive).
    features: {'sim_clock': bool, 'assume_synced': bool, 'allow_synthetic_clock': bool} 중 그 프로세스가 가진 옵션만.
    environ: 보통 os.environ. argv: 보통 sys.argv(ROS 인자 검사용)."""
    name = profile or DEFAULT_PROFILE
    if name not in KNOWN_PROFILES:
        return ['UNKNOWN_DEPLOY_PROFILE:%r (가능: %s)' % (name, ','.join(KNOWN_PROFILES))]
    used = {k: bool(v) for k, v in features.items()}
    unknown = sorted(set(used) - set(ALLOWED))
    if unknown:                                    # 호출부 오타를 조용히 무시하지 않는다
        return ['UNKNOWN_FEATURE:%s' % ','.join(unknown)]
    used['ros_use_sim_time'] = ros_args_use_sim_time(argv)
    test_env = sorted(k for k in environ if k.startswith(TEST_ENV_PREFIX))
    used['test_env'] = bool(test_env)
    raw = environ.get(STARTUP_TIMEOUT_ENV, '')
    extended = False
    if raw != '':
        try:
            value = float(raw)
            # 0 이하·NaN·무한대는 감시를 사실상 끄거나 즉시 끝내는 값이다. 기본보다 긴 값만 '연장'으로 본다.
            if not (value == value) or value in (float('inf'), float('-inf')) or value <= 0:
                return ['INVALID_%s:%r' % (STARTUP_TIMEOUT_ENV, raw)]
            extended = value > startup_default_s
        except ValueError:
            return ['INVALID_%s:%r' % (STARTUP_TIMEOUT_ENV, raw)]
    used['startup_timeout_extended'] = extended
    out = []
    for feature, on in used.items():
        if on and name not in ALLOWED[feature]:
            detail = ','.join(test_env) if feature == 'test_env' else ''
            out.append('TEST_FEATURE_FORBIDDEN:%s:profile=%s%s' % (feature, name, (':' + detail) if detail else ''))
    return out


def enforce(process: str, profile: Optional[str], features: Mapping[str, bool],
            environ: Optional[Mapping[str, str]] = None, argv: Optional[Iterable[str]] = None,
            startup_default_s: float = 20.0) -> str:
    """검사 후 통과하면 실제 프로파일 이름을 돌려주고, 위반이면 이유를 모두 stderr에 쓰고 종료(78). ROS 초기화 전에 부른다."""
    env = os.environ if environ is None else environ
    args = sys.argv if argv is None else argv
    found = problems(profile, features, env, args, startup_default_s)
    name = profile or DEFAULT_PROFILE
    if found:
        for why in found:
            print('%s: DEPLOY_PROFILE_REJECTED %s' % (process, why), file=sys.stderr, flush=True)
        sys.exit(EXIT_CONFIG)
    _state.update(checked=True, profile=name, test_hooks=name in TEST_PROFILES)
    print('%s: deploy_profile=%s test_hooks=%s' % (process, name, _state['test_hooks']), flush=True)
    return name


def test_hooks_allowed() -> bool:
    """고장 주입 지점이 확인하는 값. enforce()를 통과한 시험 프로파일 프로세스에서만 True."""
    return bool(_state['checked'] and _state['test_hooks'])


def add_argument(parser, default: Optional[str] = None) -> None:
    """argparse에 --deploy-profile 추가. choices로 막지 않고 problems()가 이름을 검사한다(오류 문구를 한 곳에서 낸다)."""
    parser.add_argument('--deploy-profile', default=default,
                        help='배포 프로파일(%s). 생략하면 %s — 시험 기능(sim-clock·assume-synced·합성 시계·D5_TEST_*) 금지'
                             % ('|'.join(KNOWN_PROFILES), DEFAULT_PROFILE))
