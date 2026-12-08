"""통합 후보의 단위 시험 전체(ROS 환경 source는 이 파일이 한다). 실행: python3 -s -B tests/run_unit_all.py
D5 단위, Fleet 어댑터 정합성, P0-3 시계 모듈 원본 시험(복사한 모듈 대상), 통합 시계 연결 시험, 4C 연결·결속 시험.
시험을 하나도 실행하지 않은 파일(출력에 'Ran N tests'가 없거나 0)은 종료 코드가 0이어도 실패로 센다."""
import re
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
EXP = HERE.parent
REPO = EXP.parents[1]
DIST = REPO.parent / 'Capstone1_limo_distributed_20261126/capstone_ws/install/dist'
SUITES = [t for t in ('test_d5_unit.py', 'test_adapter_reconcile.py', 'test_p03_modules.py', 'test_clock_link.py', 'test_filters.py', 'test_sp1.py', 'test_depth_start.py',
                    'test_clock_channel.py', 'test_spawn_clock_pair.py', 'test_4c_integration.py', 'test_link_policy.py',
                    'test_clock_ingest_wire.py', 'test_clock_binding.py', 'test_clock_harness.py') if (HERE / t).exists()]
# 4C 결속·해석 모듈의 시험(별도 담당 파일)은 모듈 경로와 C++가 만든 기준 바이트가 필요하다. 기준 바이트는 C++ 단위(ctest)를
# CLOCK_INGEST_FIXTURE=<이 경로>로 돌려 만든다. 없으면 W3 시험이 실패한다(건너뛰지 않는다).
CLOCK_ENV = ('export PYTHONPATH="%s:%s:${PYTHONPATH:-}" CLOCK_INGEST_FIXTURE="%s"; '
             % (EXP / 'candidate/edge_link', EXP / 'candidate/clock_sync', EXP / 'build_ingest/w3-cpp.bin'))
CLOCK_SUITES = ('test_clock_ingest_wire.py', 'test_clock_binding.py')
rc = 0
for t in SUITES:
    if t in CLOCK_SUITES:                    # 실행 구문(__main__)이 없는 파일이라 unittest로 부른다
        where, run = HERE, '-m unittest -v "%s"' % Path(t).stem
    else:
        where, run = REPO, '"%s"' % (HERE / t)
    cmd = ('set +u; source /opt/ros/humble/setup.bash; source "%s/setup.bash"; export PYTHONDONTWRITEBYTECODE=1; '
           '%scd "%s" && python3 -s -B %s' % (DIST, CLOCK_ENV if t in CLOCK_SUITES else '', where, run))
    p = subprocess.run(['bash', '-c', cmd], capture_output=True, text=True, timeout=150)
    out = p.stdout + p.stderr
    ran = re.findall(r'^Ran (\d+) tests? in', out, re.M)
    empty = not ran or int(ran[-1]) == 0
    tail = '\n'.join(out.strip().splitlines()[-4:])
    print('== %s rc=%d%s\n%s' % (t, p.returncode, ' NO_TESTS_RAN' if empty else '', tail), flush=True)
    rc |= p.returncode != 0 or empty
sys.exit(rc)
