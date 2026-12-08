"""하네스 evidence용 진입점(하네스는 bash 직접 실행을 허용하지 않음): 새 run 디렉터리에서 격리 E2E 스크립트를 실행하고 종료 코드를 그대로 돌려준다.
기존 run 디렉터리는 덮어쓰지 않는다(시각 기반 새 이름)."""
import sys as _s; _s.dont_write_bytecode = True  # 하네스 범위 안에 __pycache__를 만들지 않음

import os, subprocess, sys, time
from pathlib import Path
here = Path(__file__).resolve().parents[1]; root = here.parents[1]
out = root / "experiments/dist_sim_runs_20261126_G7w2" / f"run_{time.strftime('%Y%m%dT%H%M%S')}_isolated"
r = subprocess.run([str(here / "tests/run_isolated.sh")], env=dict(os.environ, DS_OUT=str(out), PYTHONDONTWRITEBYTECODE="1"))
sys.exit(r.returncode)
