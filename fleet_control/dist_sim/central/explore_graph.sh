#!/usr/bin/env bash
# 탐색용(시험 아님): netns 안에서 Edge Gazebo 그래프만 띄워 토픽·타입·발행자 목록과 TF 프레임을 기록한다. 결과는 새 OUT에만.
set -eo pipefail
if [ "${1:-}" != "--inner" ]; then : "${OUT:?OUT 필요}"; [ ! -e "$OUT" ] || exit 3; mkdir -p "$OUT"; export OUT; exec unshare -rn "$0" --inner; fi
HERE="$(cd "$(dirname "$0")/.." && pwd)"; REPO="$(cd "$HERE/../.." && pwd)"
set +u; source /opt/ros/humble/setup.bash; source "$REPO/capstone_ws/install/setup.bash"; source "$HERE/env.sh"; ip link set lo up
export IGN_PARTITION="dsx_$$" IGN_IP=127.0.0.1 ROS_LOG_DIR="$OUT/roslog" ROS_DOMAIN_ID=$DS_EDGE_DOMAIN
setsid ros2 launch "$HERE/launch/edge_gazebo.launch.py" > "$OUT/edge.log" 2>&1 & G=$!
trap 'kill -INT -- -$G 2>/dev/null; sleep 3; kill -KILL -- -$G 2>/dev/null; true' EXIT
sleep 40
ros2 topic list -t --no-daemon > "$OUT/topics.txt" 2>&1 || true
for t in /scan /odom /odom_gz_raw /odom_nav2 /odometry/lidar_odom /imu /imu_gz_raw /tf /tf_static /clock /camera/depth/image_raw /camera/color/image_raw; do
  echo "== $t" >> "$OUT/rates.txt"; timeout 6 ros2 topic hz "$t" --window 20 2>&1 | tail -2 >> "$OUT/rates.txt" || true; done
timeout 8 ros2 run tf2_tools view_frames -o "$OUT/frames" > /dev/null 2>&1 || true
