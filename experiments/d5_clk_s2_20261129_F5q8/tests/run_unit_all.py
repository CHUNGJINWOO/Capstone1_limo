"""통합 후보의 단위 시험 전체(ROS 환경 source는 이 파일이 한다). 실행: python3 -s -B tests/run_unit_all.py
D5 단위 43, Fleet 어댑터 정합성 3, P0-3 시계 모듈 원본 시험 21(복사한 모듈 대상), 통합 시계 연결 시험."""
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
EXP = HERE.parent
REPO = EXP.parents[1]
DIST = REPO.parent / 'Capstone1_limo_distributed_20261126/capstone_ws/install/dist'
SUITES = [t for t in ('test_d5_unit.py', 'test_adapter_reconcile.py', 'test_p03_modules.py', 'test_clock_link.py', 'test_filters.py', 'test_sp1.py', 'test_depth_start.py') if (HERE / t).exists()]
rc = 0
for t in SUITES:
    cmd = ('set +u; source /opt/ros/humble/setup.bash; source "%s/setup.bash"; export PYTHONDONTWRITEBYTECODE=1; '
           'cd "%s" && python3 -s -B "%s"' % (DIST, REPO, HERE / t))
    p = subprocess.run(['bash', '-c', cmd], capture_output=True, text=True, timeout=150)
    tail = '\n'.join((p.stdout + p.stderr).strip().splitlines()[-4:])
    print('== %s rc=%d\n%s' % (t, p.returncode, tail), flush=True)
    rc |= p.returncode != 0
sys.exit(rc)
