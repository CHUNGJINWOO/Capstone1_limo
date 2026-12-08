"""통합 후보의 단위 시험 전체(ROS 환경 source는 이 파일이 한다). 실행: python3 -s -B tests/run_unit_all.py
D5 단위, Fleet 어댑터 정합성, P0-3 시계 모듈 원본 시험(복사한 모듈 대상), 통합 시계 연결 시험, 4C 연결·결속 시험.
필수 파일 누락, 0건 실행(출력에 'Ran N tests'가 없거나 0), 건너뜀, C++ 단위 결과 누락·낡음은 모두 실패다."""
import re
import subprocess
import sys
from pathlib import Path
from xml.etree import ElementTree

HERE = Path(__file__).resolve().parent
EXP = HERE.parent
REPO = EXP.parents[1]
DIST = REPO.parent / 'Capstone1_limo_distributed_20261126/capstone_ws/install/dist'
# 필수 시험 목록. 파일이 없으면 건너뛰지 않고 **실패**다.
SUITES = ['test_d5_unit.py', 'test_adapter_reconcile.py', 'test_p03_modules.py', 'test_clock_link.py', 'test_filters.py', 'test_sp1.py',
          'test_depth_start.py', 'test_clock_channel.py', 'test_spawn_clock_pair.py', 'test_4c_integration.py', 'test_link_policy.py',
          'test_clock_ingest_wire.py', 'test_clock_binding.py', 'test_clock_harness.py', 'test_clock_evidence.py',
          'test_preserve_rules.py', 'test_gate_arm_expiry.py',          # [P0] 만료된 arm 요청 회귀(2026-11-29)
          'test_acl_verdict.py',              # ACL 판정 v3: 충돌 ≠ 거부(2026-11-29)
          'test_g3g4_crash_judge.py',         # G3·G4 조건부 '나'안 충돌 시점 판정
          'test_gate_arm_binding.py',         # [P1] 대기 arm 요청·세대 결속과 세션 회수(H7t4, 수동 병합)
          'test_fence_v3.py',                 # [V3] Fence = 데이터 유효성·주행 차단(프로세스 종료 없음)
          'test_close_session_central.py',    # [V3] close_session Central 연결(결속기·게이트)
          'test_v3b_shutdown.py',             # [V3b] 정리 단계 수정·Nav2 TF 뒤 기동·관측 창
          'test_timeline_events.py',          # [V3e] 승인 전이 사건·k11a 회귀
          'test_edge_timeline_check.py',      # [V3e] 독립 Edge 관측 대조(보고 전용)
          'test_v3f_ordered_shutdown.py']     # [V3f] 정렬된 종료(게이트·시계 수신부)
# 임시 폴더를 만들고 지우는 시험(보존 도구): 비특권 mount 이름공간의 새 tmpfs /tmp에서만 돌려 호스트 /tmp에 닿지 않게 한다.
ISOLATED = ('test_preserve_rules.py',)
# 4C 결속·해석 모듈의 시험(별도 담당 파일)은 모듈 경로와 C++가 만든 기준 바이트가 필요하다. 기준 바이트는 C++ 단위(ctest)를
# CLOCK_INGEST_FIXTURE=<이 경로>로 돌려 만든다. 없으면 W3 시험이 실패한다(건너뛰지 않는다).
CLOCK_ENV = ('export PYTHONPATH="%s:%s:${PYTHONPATH:-}" CLOCK_INGEST_FIXTURE="%s"; '
             % (EXP / 'candidate/edge_link', EXP / 'candidate/clock_sync', EXP / 'build_ingest/w3-cpp.bin'))
CLOCK_SUITES = ('test_clock_ingest_wire.py', 'test_clock_binding.py')
CTEST_XML = EXP / 'build_ingest/build/clock_ingest/test_results/clock_ingest/test_frame.gtest.xml'


def verdict(returncode, output):
    """한 시험 파일의 판정. 실행한 시험이 없거나, 건너뛴 시험이 있으면 종료 코드가 0이어도 실패다. 반환 (통과, 사유)."""
    ran = re.findall(r'^Ran (\d+) tests? in', output, re.M)
    if not ran or int(ran[-1]) == 0:
        return False, 'NO_TESTS_RAN'
    skipped = re.search(r'^(?:OK|FAILED) \(.*?skipped=(\d+)', output, re.M)
    if skipped and int(skipped.group(1)):
        return False, 'SKIPPED_TESTS:%s' % skipped.group(1)
    return (returncode == 0, 'OK' if returncode == 0 else 'FAILED')


def ctest_problem(xml=CTEST_XML, sources=EXP / 'clock_ingest'):
    """C++ 단위 결과가 있고, 1건 이상 통과·실패 0이며, 어떤 원본보다도 새것인가. 문제 문자열 또는 None."""
    try:
        root = ElementTree.parse(xml).getroot()
        tests, bad = int(root.get('tests')), int(root.get('failures')) + int(root.get('errors'))
        skipped = int(root.get('disabled') or 0) + int(root.get('skipped') or 0)
    except (OSError, ElementTree.ParseError, TypeError, ValueError):
        return 'CTEST_RESULT_MISSING'
    if tests <= 0 or bad or skipped:
        return 'CTEST_NOT_CLEAN tests=%d failures=%d skipped=%d' % (tests, bad, skipped)
    newest = max((f.stat().st_mtime for f in sources.rglob('*') if f.is_file()), default=None)
    if newest is None or Path(xml).stat().st_mtime < newest:
        return 'CTEST_RESULT_OLDER_THAN_SOURCES'
    return None


def main():
    rc = 0
    for t in SUITES:
        if not (HERE / t).is_file():
            print('== %s MISSING_REQUIRED_SUITE' % t, flush=True)
            rc = 1
            continue
        if t in CLOCK_SUITES:                    # unittest discovery 방식으로 부른다
            where, run = HERE, '-m unittest -v "%s"' % Path(t).stem
        else:
            where, run = REPO, '"%s"' % (HERE / t)
        # [V3 2026-11-30] close_session 메시지(CloseSession)는 후보의 build_close 사본에만 있다 → DIST 뒤에 덧씌운다(실행기와 같은 순서).
        cmd = ('set +u; source /opt/ros/humble/setup.bash; source "%s/setup.bash"; source "%s/build_close/install/local_setup.bash"; '
               'export PYTHONDONTWRITEBYTECODE=1; '
               '%scd "%s" && python3 -s -B %s' % (DIST, EXP, CLOCK_ENV if t in CLOCK_SUITES else '', where, run))
        argv = ['bash', '-c', cmd]
        if t in ISOLATED:
            argv = ['unshare', '-rm', 'bash', '-c', 'mount -t tmpfs -o size=64m tmpfs /tmp && unset TMPDIR && ' + cmd]
        p = subprocess.run(argv, capture_output=True, text=True, timeout=150)
        out = p.stdout + p.stderr
        ok, why = verdict(p.returncode, out)
        tail = '\n'.join(out.strip().splitlines()[-4:])
        print('== %s rc=%d %s\n%s' % (t, p.returncode, why, tail), flush=True)
        rc |= not ok
    why = ctest_problem()
    print('== C++ ctest result: %s' % (why or 'OK'), flush=True)
    print('UNIT_ALL=%s' % ('FAILED' if rc or why else 'OK'))
    return 1 if rc or why else 0


if __name__ == '__main__':
    sys.exit(main())
