"""기동 감시: 정해진 시간 안에 '준비됨'에 이르지 못하면 스택을 남기고 프로세스를 끝낸다(fail-closed).

왜 필요한가(SECWD a08): 보안 구성에서 central_net이 준비 로그 없이 사라졌다(당시 '무응답'으로 적었으나 콘솔 기록상 SIGSEGV였다).
시작 단계가 남지 않으면 어디서 죽었는지 알 수 없다. 또 시작 중에 멈춘 프로세스는 살아 있어 보이지만 아무 일도 하지 않으므로, 원인을
남기고 죽는 편이 낫다 — 죽으면 상위 감시(launch·systemd)가 알 수 있고 명령 경로는 열리지 않는다.
동작: faulthandler는 파이썬과 별개인 C 감시 스레드라, 주 스레드가 C 확장(DDS 참가자 생성) 안에서 막혀도 동작한다.
단위: 시간[s]. 한도는 D5_STARTUP_TIMEOUT_S(기본 20 s). 시험용 D5_TEST_STARTUP_STALL=<프로세스 이름>은 'participant' 단계 뒤에 멈춘다.
"""
import faulthandler
import os
import sys
import time

_t0 = time.monotonic()
_name = '?'


def arm(name, default_s=20.0):
    global _name, _t0
    _name, _t0 = name, time.monotonic()
    faulthandler.enable(file=sys.stderr)          # SIGSEGV·SIGABRT에서도 파이썬 스택을 남긴다(a08: SIGSEGV 원인 위치 확인용)
    limit = float(os.environ.get('D5_STARTUP_TIMEOUT_S', default_s))
    faulthandler.dump_traceback_later(limit, exit=True, file=sys.stderr)     # 한도 초과 → 모든 스레드 스택 + 종료 코드 1
    stage('init', 'limit_s=%g' % limit)


def stage(step, extra=''):
    print('%s: startup stage=%s t=%.3f %s' % (_name, step, time.monotonic() - _t0, extra), flush=True)
    # D6-HOOK-1: 배포 검사(deploy_guard.enforce)를 통과한 시험 프로파일 프로세스에서만 멈춤을 주입한다.
    # 검사를 부르지 않은 진입점은 test_hooks_allowed()가 False라 환경변수가 있어도 주입하지 않는다(fail-closed).
    if step == 'participant' and os.environ.get('D5_TEST_STARTUP_STALL') == _name and _test_hooks_allowed():
        stage('stall-injected')
        time.sleep(3600)


def _test_hooks_allowed():
    try:
        import deploy_guard
    except ImportError:              # 모듈이 없으면 주입 금지
        return False
    return deploy_guard.test_hooks_allowed()


def ready():
    faulthandler.cancel_dump_traceback_later()
    stage('ready')
