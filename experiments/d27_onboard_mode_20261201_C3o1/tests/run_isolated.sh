#!/usr/bin/env bash
# 격리 실행: 별도 네트워크 공간(unshare, 루프백만) + 도메인 94 + UDP 루프백. 실차·다른 ROS 그래프에 닿지 않는다.
# 사용: run_isolated.sh <새 실행 폴더 이름> [장면 …]
set -eo pipefail
HERE="$(cd "$(dirname "$0")/.." && pwd)"; ROOT="$(cd "$HERE/../.." && pwd)"
RUN="$HERE/runs/$1"; shift
[ -e "$RUN" ] && { echo "이미 있는 실행 폴더: $RUN (덮어쓰지 않음)" >&2; exit 2; }
mkdir -p "$RUN/roslog"
source /opt/ros/humble/setup.bash; source "$ROOT/capstone_ws/install/setup.bash"
export ROS_DOMAIN_ID=94 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR="$RUN/roslog" PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
export FASTRTPS_DEFAULT_PROFILES_FILE="$ROOT/experiments/d15_field_run_20261130_H1m7/candidate/central/fastdds_loopback.xml"
unset ROS_SECURITY_ENABLE ROS_DISCOVERY_SERVER
exec flock -n /tmp/d5_vnet.lock unshare -rn sh -c 'ip link set lo up && ip link set lo multicast on && exec timeout 240 python3 -s -u "$@"' sh "$HERE/tests/onboard_chain_test.py" "$RUN" "$@"
