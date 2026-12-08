#!/usr/bin/env bash
# 저장 지도 항법 dry-run 확인. 사용: s0_nav.sh <새 결과 이름> <지도 원본 run>
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash; source ../../../capstone_ws/install/setup.bash; source ws/install/setup.bash
FP=$(cd ../../field_prep_20261127_L7q2 && pwd); N=$1; mkdir results/$N || exit 9
for r in runs/*/; do [ -f "$r/pgids" ] && [ ! -f "$r/down_leftover_after_sigint.txt" ] && python3 s0_down.py "$r" >/dev/null; done
RUN=$(./s0_fresh.sh $N --agent-overlay $FP/sim_agent_v4s_ws/install/local_setup.bash --nav2-c2 --lidar-jitter --scan-fix --nav-dry-run --registry-from $2 | tail -1) || { echo STACK_START_FAILED; exit 3; }
ROS_DOMAIN_ID=231 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp timeout -s INT 420 python3 s0_nav_dryrun.py $RUN results/$N/nav > results/$N/nav.log 2>&1
echo "nav rc=$? run=$RUN $(tail -1 results/$N/nav.log)" | tee results/$N/matrix.txt
python3 s0_down.py $RUN > results/$N/down.log 2>&1
echo NAV_DONE
