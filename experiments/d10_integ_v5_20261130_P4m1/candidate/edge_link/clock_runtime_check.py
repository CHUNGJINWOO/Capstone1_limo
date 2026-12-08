"""발행자 GID 참가자 비교 규칙을 **확인한 DDS 실행 환경에만** 허용한다(4C).

기능: 설치본(파일)과 실제로 적재된 라이브러리의 이름·판본, 단조 시계 구현을 확인하고 하나라도 다르면 사유 문자열을 돌려준다.
역할: 실행기(spawn_clock_pair.py), Central의 central_net, LIMO의 edge_clock_reporter가 시작할 때 부른다. 사유가 있으면 시작하지 않는다
      (종료 코드 78). 우회 옵션이나 환경변수는 두지 않는다 — 확인하지 않은 환경에서는 시계 증거가 없고 주행은 닫힌 채로 남는다.
데이터 흐름: AMENT_PREFIX_PATH(앞이 우선인 overlay 순서)의 package.xml·config.h → 설치 판본. /proc/self/maps → 적재된 libfastrtps.
왜 필요한가: "GID 24 B = GUID prefix 12 + 엔티티 4 + 0 8"과 "한 context(참가자)의 writer는 앞 12 B가 같다"는 아래 판본에서
      같은 PC로 확인한 것이다(G-4). 다른 RMW·판본에서는 GID의 뜻이 달라질 수 있어 참가자 비교가 거짓 판정을 낼 수 있다.
한계: 각 프로세스는 **자기** 환경만 본다. 원격 상대(LIMO 또는 Central)의 판본은 여기서 알 수 없다. 파일 판본 확인은 의도적 위조를 막는
      수단이 아니며, GID 일치는 인증이 아니다.
시계: C++ 수신부가 찍는 rx_mono_ns(CLOCK_MONOTONIC)와 Python의 time.monotonic_ns()를 같은 축에서 비교하려면 둘이 같은 시계여야 한다.
"""
from __future__ import annotations

import os
import re
import time
from pathlib import Path
from typing import Iterable, Mapping, Optional

VERIFIED_RMW = 'rmw_fastrtps_cpp'
VERIFIED_PACKAGES = {'rmw_fastrtps_cpp': '6.2.11', 'rmw_fastrtps_shared_cpp': '6.2.11'}
VERIFIED_FASTRTPS = '2.6.12'
MONOTONIC_IMPL = 'clock_gettime(CLOCK_MONOTONIC)'


def monotonic_problem(implementation: Optional[str] = None) -> Optional[str]:
    """Python의 단조 시계가 CLOCK_MONOTONIC이 아니면 사유를 돌려준다."""
    impl = implementation if implementation is not None else time.get_clock_info('monotonic').implementation
    return None if impl == MONOTONIC_IMPL else 'MONOTONIC_CLOCK_NOT_VERIFIED:%s' % impl


def _first_text(prefixes: Iterable[str], relative: str) -> Optional[str]:
    """overlay 순서에서 처음 나오는 파일의 내용. 뒤 prefix의 같은 파일은 가려진 것이므로 보지 않는다."""
    for prefix in prefixes:
        path = Path(prefix) / relative
        if path.is_file():
            try:
                return path.read_text(errors='replace')
            except OSError:
                return None
    return None


def install_problem(env: Optional[Mapping[str, str]] = None) -> Optional[str]:
    """ROS를 시작하지 않고 확인할 수 있는 것: 선택된 RMW 이름, 설치 판본, 단조 시계."""
    env = os.environ if env is None else env
    rmw = env.get('RMW_IMPLEMENTATION')
    if rmw and rmw != VERIFIED_RMW:
        return 'RMW_NOT_VERIFIED:%s' % rmw[:60]
    prefixes = [p for p in env.get('AMENT_PREFIX_PATH', '').split(':') if p]
    if not prefixes:
        return 'AMENT_PREFIX_PATH_EMPTY'
    for name, want in VERIFIED_PACKAGES.items():
        text = _first_text(prefixes, 'share/%s/package.xml' % name)
        found = re.search(r'<version>\s*([^<\s]+)\s*</version>', text or '')
        if found is None or found.group(1) != want:
            return 'PACKAGE_VERSION_NOT_VERIFIED:%s=%s' % (name, found.group(1)[:20] if found else 'MISSING')
    text = _first_text(prefixes, 'include/fastrtps/fastrtps/config.h')         # Humble의 설치 배치: include/<패키지>/<머리글>
    found = re.search(r'#define\s+FASTRTPS_VERSION_STR\s+"([^"]+)"', text or '')
    if found is None or found.group(1) != VERIFIED_FASTRTPS:
        return 'PACKAGE_VERSION_NOT_VERIFIED:fastrtps=%s' % (found.group(1)[:20] if found else 'MISSING')
    return monotonic_problem()


def loaded_problem(identifier: str, maps_text: str) -> Optional[str]:
    """이 프로세스에 실제로 올라온 구현을 확인한다. identifier = rmw_get_implementation_identifier()의 값."""
    if identifier != VERIFIED_RMW:
        return 'RMW_NOT_VERIFIED:%s' % str(identifier)[:60]
    libs = {line.split()[-1] for line in maps_text.splitlines() if 'libfastrtps.so' in line}
    want = 'libfastrtps.so.%s' % VERIFIED_FASTRTPS
    if not libs:
        return 'FASTRTPS_NOT_LOADED'
    bad = sorted(p for p in libs if Path(p).name != want)
    return 'FASTRTPS_LOADED_NOT_VERIFIED:%s' % Path(bad[0]).name[:60] if bad else None


def runtime_problem() -> Optional[str]:
    """노드를 만든 **뒤** 부른다(그 전에는 RMW 라이브러리가 올라오지 않았을 수 있다)."""
    why = install_problem()
    if why is not None:
        return why
    from rclpy.utilities import get_rmw_implementation_identifier       # ROS 없이 import해도 위 함수들은 쓸 수 있게 늦게 부른다
    with open('/proc/self/maps') as f:
        maps_text = f.read()
    return loaded_problem(get_rmw_implementation_identifier(), maps_text)
