"""하네스 evidence용 Gazebo E2E 진입점: 새 run 디렉터리(시각 기반)에서 run_gazebo.sh를 실행하고 종료 코드를 돌려준다. 기존 기록은 덮어쓰지 않는다."""
import sys as _s; _s.dont_write_bytecode = True  # 하네스 범위 안에 __pycache__를 만들지 않음

import os, subprocess, sys, time
from pathlib import Path
here = Path(__file__).resolve().parents[1]; root = here.parents[1]
out = root / "experiments/dist_sim_runs_20261126_G7w2" / f"run_{time.strftime('%Y%m%dT%H%M%S')}_gazebo"
sys.exit(subprocess.run([str(here / "tests/run_gazebo.sh")], env=dict(os.environ, DS_OUT=str(out), PYTHONDONTWRITEBYTECODE="1")).returncode)
