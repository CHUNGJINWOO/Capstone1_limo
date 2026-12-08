#!/usr/bin/env bash
# [Claude-05] 2D 모의 목표 주행(격리 netns, 공용 시험 잠금). 사용: run_course.sh <새 이름> <stack 폴더> <nav2 yaml>
set -eo pipefail
P="$(cd "$(dirname "$0")/.." && pwd)"; D28="$(cd "$P/.." && pwd)"; ROOT="$(cd "$D28/../.." && pwd)"; RUN="$D28/runs/05_${1:?name}"
STACK="$(cd "${2:?stack}" && pwd)"; NAV2="$(cd "$(dirname "${3:?yaml}")" && pwd)/$(basename "$3")"
[ ! -e "$RUN" ] || { echo "이미 있음: $RUN" >&2; exit 2; }; mkdir -p "$RUN/roslog"; cp "$NAV2" "$RUN/nav2_used.yaml"
source /opt/ros/humble/setup.bash; source "$ROOT/capstone_ws/install/setup.bash"
export ROS_DOMAIN_ID=95 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR="$RUN/roslog" PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
export FASTRTPS_DEFAULT_PROFILES_FILE="$ROOT/experiments/d15_field_run_20261130_H1m7/candidate/central/fastdds_loopback.xml"
exec flock -w 300 /tmp/d5_vnet.lock unshare -rn sh -c 'ip link set lo up && ip link set lo multicast on || exit 9
  exec timeout -s INT 420 python3 -s -u "$@"' sh "$P/tests/goal_course.py" "$STACK" "$NAV2" "$RUN"
