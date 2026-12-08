#!/usr/bin/env bash
# 격리 실행. 사용: run_spin_check.sh <새 실행 이름>
set -eo pipefail
H="$(cd "$(dirname "$0")" && pwd)"; RUN="$H/../runs/${1:?name}"
[ ! -e "$RUN" ] || { echo "이미 있음" >&2; exit 2; }; mkdir -p "$RUN/roslog"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=98 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR="$RUN/roslog" PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
exec flock -w 5400 /tmp/d5_vnet.lock unshare -rnm sh -c 'ip link set lo up && ip link set lo multicast on || exit 9
  mount -t tmpfs -o size=256m,mode=1777,nosuid,nodev spin-shm /dev/shm || exit 9
  timeout -s INT -k 10 150 /usr/bin/python3 -s -u -B "$0" "$1"' "$H/spin_check.py" "$RUN" 2>&1 | tee "$RUN/console.log"
