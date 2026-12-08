#!/usr/bin/env bash
# 알려진 위치 상자 대조(C2 vs 미적용). 사용: s0_boxcheck.sh <결과 이름>
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash; source ../../../capstone_ws/install/setup.bash; source ws/install/setup.bash
FP=$(cd ../../field_prep_20261127_L7q2 && pwd); OV=$FP/sim_agent_v3_ws/install/local_setup.bash; B=results/$1; mkdir -p $B
for r in runs/*/; do [ -f "$r/pgids" ] && [ ! -f "$r/down_leftover_after_sigint.txt" ] && python3 s0_down.py "$r" >/dev/null; done
for c in ${S0_BOX_CONDS:-c2 noc2}; do
  extra=""; [ $c = c2 ] && extra=--nav2-c2
  RUN=$(./s0_fresh.sh $1_$c --agent-overlay $OV $extra | tail -1) || { echo "$c START_FAILED" | tee -a $B/matrix.txt; continue; }
  (export ROS_DOMAIN_ID=231 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
   for k in box removed; do
     if [ $k = box ]; then timeout 30 python3 s0_sim_obstacle.py 1.7 0.3 0.1; else timeout 30 python3 s0_sim_obstacle.py none 1.7 0.3; fi | tee -a $B/matrix.txt
     sleep 8
     timeout -s INT 15 ros2 bag record -o $B/${c}_$k /local_costmap/costmap /scan /tf /tf_static /depth_obstacles/points > $B/${c}_$k.rec.log 2>&1
   done)
  for k in box removed; do
    timeout 90 python3 $FP/robot/check_box_in_costmap.py $B/${c}_$k --box 1.6 0.3 --last 15 --json $B/${c}_$k.json > $B/${c}_$k.check.log 2>&1; rc=$?
    echo "$c $k rc=$rc $(python3 -c "import json;d=json.load(open('$B/${c}_$k.json'));print('reflected=',d['reflected'],'frac=',d['fraction_costmaps_with_lethal'],'nearest=',d['nearest_lethal_median_m'],'scan=',d['scan_points_median'])" 2>/dev/null)" | tee -a $B/matrix.txt
  done
  python3 s0_down.py $RUN > $B/${c}.down.log 2>&1
done
