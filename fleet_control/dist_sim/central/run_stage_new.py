"""하네스 evidence 진입점: python3 -I run_stage_new.py <sensors|slam|nav|explore>
항상 고정 Edge 계약 사본(CP-G08, pinned_edge_20261126T090409 — 소스·빌드 해시 기록)을 DIST_WS로 쓰고, 실행마다 새 run 디렉터리를 만든다.
claude-01의 install/dist 재빌드는 이 시험 결과에 영향을 주지 않는다."""
import sys as _s; _s.dont_write_bytecode = True
import os, subprocess, sys, time
from pathlib import Path
stage = sys.argv[1]; assert stage in ("sensors", "slam", "nav", "explore")
here = Path(__file__).resolve().parent; root = here.parents[2]
exp = root / "experiments/dist_central_autonomy_20261126_G7w2"
env = dict(os.environ, STAGE=stage, PYTHONDONTWRITEBYTECODE="1", DIST_WS=str(exp / "pinned_edge_20261126T090409/wsview"),
           DS_OUT=str(exp / "runs" / f"run_{time.strftime('%Y%m%dT%H%M%S')}_{stage}_ev"))
sys.exit(subprocess.run([str(here / "run_gz_central.sh")], env=env).returncode)
