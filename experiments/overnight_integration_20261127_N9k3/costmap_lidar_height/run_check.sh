#!/usr/bin/env bash
# 실차 bag 재생으로 LiDAR costmap 높이 필터를 비교한다(하드웨어·로봇 접속 없음, ROS_DOMAIN_ID=232, localhost).
# 변형: deployed(설정 그대로) / minh(-0.10: scan min_obstacle_height) / fpz(배포 설정 + base_footprint→base_link z=+0.145 보정 TF)
# 사용: run_check.sh <bag 폴더> <출력 폴더(신규)>
set -eo pipefail
BAG=$1; OUT=$2; HERE=$(cd "$(dirname "$0")" && pwd); REPO=$(cd "$HERE/../../.." && pwd)
SRC=$HERE/../deployed_reconstruct/src/limo_capstone/config/integrated_nav2_params.yaml
mkdir "$OUT"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=232 ROS_LOCALHOST_ONLY=1 ROS2CLI_NO_DAEMON=1 ROS_LOG_DIR=$OUT/roslog
python3 "$HERE/make_params.py" "$SRC" "$OUT/deployed.yaml"; python3 "$HERE/make_params.py" "$SRC" "$OUT/minh.yaml" -0.10; cp "$OUT/deployed.yaml" "$OUT/fpz.yaml"
python3 "$HERE/make_params.py" "$SRC" "$OUT/minl.yaml" - -0.10; python3 "$HERE/make_params.py" "$SRC" "$OUT/minboth.yaml" -0.10 -0.10
for v in ${VARIANTS:-deployed minh fpz minl minboth}; do
  pids=()
  setsid ros2 run nav2_costmap_2d nav2_costmap_2d --ros-args --params-file "$OUT/$v.yaml" > "$OUT/$v.costmap.log" 2>&1 & pids+=($!)
  if [ $v = fpz ]; then
    # bag 의 /tf_static 을 다른 이름으로 돌리고, base_footprint→base_link z 만 0.145 로 바꾼 정적 TF 를 다시 발행한다
    REMAP="--remap /tf_static:=/tf_static_bag"
    setsid python3 "$HERE/republish_static_tf.py" 0.145 > "$OUT/$v.tf.log" 2>&1 & pids+=($!)
  else REMAP=""; fi
  setsid python3 "$HERE/count_costmap.py" "$OUT/$v.json" 30 > "$OUT/$v.count.log" 2>&1 & C=$!
  sleep 2
  setsid ros2 bag play "$BAG" --clock 50 --topics /tf /tf_static /scan $REMAP > "$OUT/$v.play.log" 2>&1 & pids+=($!)
  sleep 3
  ros2 lifecycle set /costmap/costmap configure >> "$OUT/$v.lifecycle.log" 2>&1
  ros2 lifecycle set /costmap/costmap activate >> "$OUT/$v.lifecycle.log" 2>&1
  wait $C
  for p in "${pids[@]}"; do kill -INT -- -$p 2>/dev/null || true; done
  sleep 2; for p in "${pids[@]}"; do kill -KILL -- -$p 2>/dev/null || true; done
  echo "$v: $(cat "$OUT/$v.json" | tr -d '\n ')"
done
