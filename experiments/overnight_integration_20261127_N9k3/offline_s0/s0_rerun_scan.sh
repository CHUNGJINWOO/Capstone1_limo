#!/usr/bin/env bash
# 스캔 입력 비교(설정 그대로 vs 수정, 모터 잠금 + 밀기)와 경로 D 재실행. 기동 래치로 전제가 실패하면 한 번 더 새 run. 새 결과 이름만.
cd "$(dirname "$0")"
FP=$(cd ../../field_prep_20261127_L7q2 && pwd); V="--agent-overlay $FP/sim_agent_v4s_ws/install/local_setup.bash --nav2-c2 --lidar-jitter --hand-push"
source /opt/ros/humble/setup.bash; source ../../../capstone_ws/install/setup.bash; source ws/install/setup.bash
down() { for r in runs/*/; do [ -f "$r/pgids" ] && [ ! -f "$r/down_leftover_after_sigint.txt" ] && python3 s0_down.py "$r" >/dev/null; done; }
mkdir results/scanfix04 || exit 9
for v in deployed_params fixed_params; do
  for k in 1 2; do
    down; X=; [ $v = fixed_params ] && X=--scan-fix
    RUN=$(./s0_fresh.sh scanfix04_${v}_a$k $V $X | tail -1) || { echo "$v a$k STACK_START_FAILED" | tee -a results/scanfix04/matrix.txt; continue; }
    ROS_DOMAIN_ID=231 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp timeout -s INT 200 python3 s0_scan_check.py $RUN results/scanfix04/${v}_a$k > results/scanfix04/${v}_a$k.log 2>&1
    rc=$?; echo "$v a$k rc=$rc run=$RUN $(tail -1 results/scanfix04/${v}_a$k.log)" | tee -a results/scanfix04/matrix.txt
    python3 s0_down.py $RUN > results/scanfix04/${v}_a$k.down.log 2>&1
    [ $rc = 0 ] && break
  done
done
echo SCAN_DONE
down; ./s0_handpush.sh handpush02
echo RERUN_DONE
