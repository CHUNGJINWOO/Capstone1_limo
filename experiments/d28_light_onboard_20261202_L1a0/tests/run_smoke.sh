#!/usr/bin/env bash
# 격리 실행(실차·다른 ROS 그래프와 분리). 사용: run_smoke.sh <새 실행 이름> [탐색 초]
set -eo pipefail
HERE="$(cd "$(dirname "$0")/.." && pwd)"; ROOT="$(cd "$HERE/../.." && pwd)"; RUN="$HERE/runs/03_$1"; shift
[ ! -e "$RUN" ] || { echo "이미 있음: $RUN" >&2; exit 2; }; mkdir -p "$RUN/roslog"
source /opt/ros/humble/setup.bash; source "$ROOT/capstone_ws/install/setup.bash"
export ROS_DOMAIN_ID=41 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR="$RUN/roslog" PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
export FASTRTPS_DEFAULT_PROFILES_FILE="$ROOT/experiments/d15_field_run_20261130_H1m7/candidate/central/fastdds_loopback.xml"
exec flock -w ${SMOKE_LOCK_WAIT:-120} /tmp/d5_vnet.lock unshare -rn sh -c 'ip link set lo up && ip link set lo multicast on && exec timeout -s INT 420 python3 -s -u "$@"' sh "$HERE/tests/smoke_judge.py" "$RUN" "$@"
