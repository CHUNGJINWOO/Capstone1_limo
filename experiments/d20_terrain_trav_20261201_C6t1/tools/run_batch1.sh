#!/usr/bin/env bash
# 연구 계산 묶음(ROS 통신 없음). 공용 시험 잠금을 잡은 상태에서 실행한다. 사용: run_batch1.sh <접미사>
set -u
cd "$(dirname "$0")/.."
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=4
S="$1"
timeout 300 taskset -c 0-7 python3 -B tools/run_synth.py "synth_base_$S" > "runs/synth_base_$S.console" 2>&1; echo "synth_base rc=$?"
timeout 300 taskset -c 0-7 python3 -B tools/run_calib_synth.py "calib_synth_$S" > "runs/calib_synth_$S.console" 2>&1; echo "calib_synth rc=$?"
set +u; source /opt/ros/humble/setup.bash; set -u
timeout 300 taskset -c 0-7 python3 -s -B tools/run_real_bags.py "real_$S" > "runs/real_$S.console" 2>&1; echo "real rc=$?"
