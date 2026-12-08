#!/usr/bin/env bash
# 격리 ROS 2(unshare -rn lo-only netns + rmw_fastrtps_cpp + loopback XML)에서 P0-3 시험 실행
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
EXP="$(cd "$HERE/.." && pwd)"
REPO="$(cd "$EXP/../.." && pwd)"
RUN_ID="${1:-ros2_20261128_01}"
OUT="$EXP/runs/$RUN_ID"
if [ "${P03_CLEAN:-0}" != 1 ]; then
  [ ! -e "$OUT" ] || { echo "run dir already exists: $OUT" >&2; exit 3; }
  mkdir -p "$OUT"
  exec "$REPO/experiments/d5_secwd_20261128_H4n8/tools/clean_env.sh" env P03_CLEAN=1 bash "$0" "$RUN_ID"
fi

exec unshare -rn bash -eo pipefail -c '
  ip link set lo up
  set +u; source /opt/ros/humble/setup.bash; set -u
  export ROS_DOMAIN_ID=227 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  export FASTRTPS_DEFAULT_PROFILES_FILE="$1"
  export ROS_LOG_DIR="$2/ros" PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
  python3 -s -B -u "$3" "$2" 2>&1 | tee "$2/ros2_e2e.log"
' bash "$REPO/experiments/d5_secwd_20261128_H4n8/candidate/central/fastdds_loopback.xml" "$OUT" "$HERE/ros2_e2e_clock_probe.py"
