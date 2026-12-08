#!/usr/bin/env bash
# C103 맵핑 costmap 구성(배포본 병합) + 배포본 obstacle_memory_node 를 실차 bag(/scan,/scan_slam,/tf,/map)으로 재생한다.
# 하드웨어 없음, ROS_DOMAIN_ID=232 localhost. 사용: run_c103.sh <bag> <출력(신규)> <재생 초>
set -eo pipefail
BAG=$1; OUT=$2; DUR=$3; RATE=${RATE:-1}; WHICH=${WHICH:-local global}; HERE=$(cd "$(dirname "$0")" && pwd); SRC=$HERE/../deployed_reconstruct/src/limo_capstone
mkdir "$OUT"; source /opt/ros/humble/setup.bash; source /home/USER_NAME/school/2026-2/Capstone1_limo/capstone_ws/install/setup.bash
export ROS_DOMAIN_ID=232 ROS_LOCALHOST_ONLY=1 ROS2CLI_NO_DAEMON=1 ROS_LOG_DIR=$OUT/roslog
for which in $WHICH; do for variant in deployed fixed; do
  tag=${which}_${variant}; python3 "$HERE/make_c103_params.py" $which $variant "$OUT/$tag.yaml"; pids=()
  setsid ros2 run nav2_costmap_2d nav2_costmap_2d --ros-args --params-file "$OUT/$tag.yaml" > "$OUT/$tag.costmap.log" 2>&1 & pids+=($!)
  PYTHONPATH=$SRC:$PYTHONPATH setsid python3 -m limo_capstone.obstacle_memory_node --ros-args -p use_sim_time:=true -p scan_topic:=/scan_slam -p publish_in_base_frame:=true > "$OUT/$tag.memory.log" 2>&1 & pids+=($!)
  setsid python3 "$HERE/c103_probe.py" "$OUT/$tag.json" $((DUR / RATE + 8)) > "$OUT/$tag.probe.log" 2>&1 & C=$!
  sleep 3
  setsid ros2 bag play "$BAG" --clock 50 --rate $RATE --topics /tf /tf_static /scan /scan_slam /map ${REAL_DEPTH:+/depth_obstacles/points} > "$OUT/$tag.play.log" 2>&1 & pids+=($!)
  sleep 2
  ros2 lifecycle set /costmap/costmap configure >> "$OUT/$tag.lifecycle.log" 2>&1; ros2 lifecycle set /costmap/costmap activate >> "$OUT/$tag.lifecycle.log" 2>&1
  wait $C
  for p in "${pids[@]}"; do kill -INT -- -$p 2>/dev/null || true; done; sleep 2; for p in "${pids[@]}"; do kill -KILL -- -$p 2>/dev/null || true; done
  echo "$tag: $(cat "$OUT/$tag.probe.log" | tail -1)"
done; done
