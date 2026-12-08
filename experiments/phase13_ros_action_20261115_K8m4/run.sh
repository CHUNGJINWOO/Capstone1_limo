#!/usr/bin/env bash
set -uo pipefail
ROOT=$(git rev-parse --show-toplevel)
OUT=$(cd "$(dirname "$0")" && pwd)
cd "$ROOT"
if [[ ${CAPSTONE_INSIDE_ISOLATION:-0} != 1 ]]; then
  echo "host network namespace: $(readlink /proc/self/ns/net)"
  exec unshare --user --map-root-user --net --mount env CAPSTONE_INSIDE_ISOLATION=1 bash "$OUT/run.sh"
fi
set -e
mount -t tmpfs -o size=64m tmpfs /dev/shm
ip link set lo up
export CAPSTONE_PRIVATE_ROS_TEST=1 ROS_DOMAIN_ID=222 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=/tmp
set +u
source /opt/ros/humble/setup.bash
set -u
{
  date --iso-8601=seconds
  echo "isolated network namespace: $(readlink /proc/self/ns/net)"
  ip -o link show
  findmnt -T /dev/shm -o TARGET,FSTYPE,OPTIONS
  printf 'ROS_DOMAIN_ID=%s ROS_LOCALHOST_ONLY=%s\n' "$ROS_DOMAIN_ID" "$ROS_LOCALHOST_ONLY"
  python3 -c 'import rclpy; from nav2_msgs.action import NavigateToPose; print("rclpy and NavigateToPose imports OK")'
  dpkg-query -W -f='${Package} ${Version}\n' ros-humble-rclpy ros-humble-nav2-msgs
} | tee "$OUT/environment.log"
run_case() {
  local name=$1; shift
  set +e
  timeout 45s "$@" >"$OUT/$name.log" 2>&1
  local rc=$?
  set -e
  echo "$name exit=$rc" | tee -a "$OUT/exits.log"
  cat "$OUT/$name.log"
}
run_case goal_boundary python3 fleet_control/tests/test_ros2_goal_boundary_isolated.py
run_case late_acceptance python3 fleet_control/tests/test_ros2_late_goal_reconciliation.py
run_case lost_terminal env CAPSTONE_TEST_CASE=lost_terminal python3 fleet_control/tests/test_ros2_isolated_action.py
