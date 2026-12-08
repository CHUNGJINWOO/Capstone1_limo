#!/usr/bin/env bash
# 실차 bag 의 /tf·/tf_static·/scan 만 재생해 변형별 local costmap 을 저장한다(로봇 없음, localhost, 변형마다 다른 Domain 230~232).
# 사용: pos_run.sh <bag> <출력 폴더(신규)> <재생 초(벽시계)> <재생 배속>
set -eo pipefail
BAG=$1; OUT=$2; DUR=$3; RATE=$4; HERE=$(cd "$(dirname "$0")" && pwd)
OLD=$HERE/../../overnight_integration_20261127_N9k3/costmap_lidar_height
mkdir "$OUT"
source /opt/ros/humble/setup.bash
one() {
  local v=$1 dom=$2 pids=() REMAP=""
  export ROS_DOMAIN_ID=$dom ROS_LOCALHOST_ONLY=1 ROS2CLI_NO_DAEMON=1 ROS_LOG_DIR=$OUT/roslog_$v
  python3 "$HERE/pos_make_params.py" $v "$OUT/$v.yaml"
  setsid ros2 run nav2_costmap_2d nav2_costmap_2d --ros-args --params-file "$OUT/$v.yaml" > "$OUT/$v.costmap.log" 2>&1 & pids+=($!)
  if [ $v = c1 ]; then REMAP="--remap /tf_static:=/tf_static_bag"; setsid python3 "$OLD/republish_static_tf.py" 0.145 > "$OUT/$v.tf.log" 2>&1 & pids+=($!); fi
  setsid python3 "$HERE/pos_probe.py" "$OUT/$v.npz" $((DUR + 6)) > "$OUT/$v.probe.log" 2>&1 & local P=$!
  sleep 2
  setsid ros2 bag play "$BAG" --clock 50 --rate $RATE --topics /tf /tf_static /scan $REMAP > "$OUT/$v.play.log" 2>&1 & pids+=($!)
  sleep 3
  ros2 lifecycle set /costmap/costmap configure >> "$OUT/$v.lifecycle.log" 2>&1
  ros2 lifecycle set /costmap/costmap activate >> "$OUT/$v.lifecycle.log" 2>&1
  wait $P
  for p in "${pids[@]}"; do kill -INT -- -$p 2>/dev/null || true; done
  sleep 2; for p in "${pids[@]}"; do kill -KILL -- -$p 2>/dev/null || true; done
  echo "$v $(cat "$OUT/$v.probe.log" | tail -1)"
}
one deployed 230 & one c2 231 & one c1 232 & wait
