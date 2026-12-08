#!/usr/bin/env bash
# [Claude-05] Claude-03의 통합 모의 시험(tests/smoke_judge.py, 읽기 전용 사용) 옆에 기록기를 붙인다. 격리 netns.
# 사용: run_probe.sh <새 이름> [탐색 초] — 환경변수 D5_STACK_DIR로 시험할 통합 폴더(기본 d28)를 바꾼다.
set -eo pipefail
P="$(cd "$(dirname "$0")/.." && pwd)"; D28="$(cd "$P/.." && pwd)"; ROOT="$(cd "$D28/../.." && pwd)"; RUN="$D28/runs/05_${1:?name}"; shift
STACK="${D5_STACK_DIR:-$D28}"
[ ! -e "$RUN" ] || { echo "이미 있음: $RUN" >&2; exit 2; }; mkdir -p "$RUN/roslog"
source /opt/ros/humble/setup.bash; source "$ROOT/capstone_ws/install/setup.bash"
export ROS_DOMAIN_ID=95 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR="$RUN/roslog" PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
export FASTRTPS_DEFAULT_PROFILES_FILE="$ROOT/experiments/d15_field_run_20261130_H1m7/candidate/central/fastdds_loopback.xml"
( cd "$STACK" && find config launch safety tests perception/light_depth perception/config localization -maxdepth 2 -type f \
  \( -name '*.py' -o -name '*.yaml' \) -print0 | sort -z | xargs -0 sha256sum ) > "$RUN/inputs.sha256"
exec flock -w 120 /tmp/d5_vnet.lock unshare -rn sh -c 'ip link set lo up && ip link set lo multicast on || exit 9
  python3 -s -u "$1" "$3" > "$3/probe.log" 2>&1 & probe=$!
  timeout -s INT 420 python3 -s -u "$2" "$3" $4; rc=$?
  kill -INT $probe 2>/dev/null; wait $probe 2>/dev/null; exit $rc' sh "$P/tests/probe_box.py" "$STACK/tests/smoke_judge.py" "$RUN" "$@"
