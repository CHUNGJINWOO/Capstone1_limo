#!/usr/bin/env bash
# 후속 확인(순차, 시뮬): ① 웹 맵핑 SLAM 스캔 입력 — 현장 설정 vs 수정(모터 잠금 + 밀기)  ② 경로 D  ③ 저장 지도 dry-run 항법
cd "$(dirname "$0")"
FP=$(cd ../../field_prep_20261127_L7q2 && pwd); V="--agent-overlay $FP/sim_agent_v4s_ws/install/local_setup.bash --nav2-c2 --lidar-jitter --hand-push"
source /opt/ros/humble/setup.bash; source ../../../capstone_ws/install/setup.bash; source ws/install/setup.bash
down() { for r in runs/*/; do [ -f "$r/pgids" ] && [ ! -f "$r/down_leftover_after_sigint.txt" ] && python3 s0_down.py "$r" >/dev/null; done; }
mkdir results/scanfix03 || exit 9
for v in deployed_params fixed_params; do
  down; X=; [ $v = fixed_params ] && X=--scan-fix
  RUN=$(./s0_fresh.sh scanfix03_$v $V $X | tail -1) || { echo "$v STACK_START_FAILED" | tee -a results/scanfix03/matrix.txt; continue; }
  ROS_DOMAIN_ID=231 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp timeout -s INT 200 python3 s0_scan_check.py $RUN results/scanfix03/$v > results/scanfix03/$v.log 2>&1
  echo "$v rc=$? run=$RUN $(tail -1 results/scanfix03/$v.log)" | tee -a results/scanfix03/matrix.txt
  python3 s0_down.py $RUN > results/scanfix03/$v.down.log 2>&1
done
echo SCAN_DONE
down; ./s0_handpush.sh handpush01
down; ./s0_nav.sh nav_dryrun01 runs/v4c2_e2e01_t1
echo FINAL_BATCH_DONE
