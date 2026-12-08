#!/usr/bin/env bash
# 격리 실행. 사용: run_isolated.sh <새 실행 이름>
set -euo pipefail
H="$(cd "$(dirname "$0")/.." && pwd)"; ROOT="$(cd "$H/../.." && pwd)"; RUN="$H/runs/$1"
[ ! -e "$RUN" ] || { echo 이미 있음; exit 2; }; mkdir -p "$RUN/roslog"
exec 8>>/tmp/d5_vnet.lock; flock -w 600 8 || exit 75
set +e
timeout -k 5 200 unshare -rnm bash -c '
  set -eo pipefail
  ip link set lo up; ip link set lo multicast on; mount -t tmpfs tmpfs /dev/shm
  export ROS_DOMAIN_ID=99 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR="$1/roslog" PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1
  source /opt/ros/humble/setup.bash
  source "$2/capstone_ws/install/limo_msgs/share/limo_msgs/local_setup.bash"
  exec python3 -s -u "$0/tests/isolated.py" "$1"' "$H" "$RUN" "$ROOT" 2>&1 | tee "$RUN/result.txt"
exit ${PIPESTATUS[0]}
