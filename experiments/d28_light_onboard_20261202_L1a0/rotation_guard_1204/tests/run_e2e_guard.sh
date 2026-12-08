#!/usr/bin/env bash
# 격리(netns+전용 /dev/shm) 실행. 실차·외부망에 닿지 않는다. 사용: run_e2e_guard.sh <새 실행 이름>
set -eo pipefail
E="$(cd "$(dirname "$0")/.." && pwd)"; RUN="$E/runs/${1:?name}"
[ ! -e "$RUN" ] || { echo "이미 있음: $RUN" >&2; exit 2; }; mkdir -p "$RUN/roslog"
sha256sum "$E"/rotation_guard_core.py "$E"/rotation_guard_node.py "$E"/tests/*.py > "$RUN/inputs.sha256"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR="$RUN/roslog" PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
exec flock -w 3600 /tmp/d5_vnet.lock unshare -rnm sh -c 'ip link set lo up && ip link set lo multicast on || exit 9
  mount -t tmpfs -o size=512m,mode=1777,nosuid,nodev guard-shm /dev/shm || exit 9
  timeout -s INT -k 10 300 /usr/bin/python3 -s -u -B "$0" "$1"' "$E/tests/e2e_guard.py" "$RUN" 2>&1 | tee "$RUN/console.log"
