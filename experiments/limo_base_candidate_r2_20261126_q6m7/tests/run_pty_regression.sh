#!/usr/bin/env bash
# PTY 회귀 시험 실행기 — 새 비특권 네트워크 이름공간(loopback만)에서 ROS_DOMAIN_ID 231로 실행한다.
# 실제 장치(/dev/ttyUSB*, /dev/ttyTHS*)는 열지 않는다. 결과는 새 runs/<run_id>/ 에만 쓴다(덮어쓰기 금지).
# 사용: tests/run_pty_regression.sh '<{"label":"/path/limo_base",...} JSON>'
set -euo pipefail
HERE="$(cd "$(dirname "$0")/.." && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
RUN_ID="run_$(date +%Y%m%dT%H%M%S)_pty"
OUT="$HERE/runs/$RUN_ID"
[ -e "$OUT" ] && { echo "exists: $OUT" >&2; exit 2; }
mkdir -p "$OUT"
BIN_JSON="$1"
exec unshare -rn bash -c '
  set -e
  ip link set lo up
  source /opt/ros/humble/setup.bash
  source "'"$ROOT"'/capstone_ws/install/limo_msgs/share/limo_msgs/local_setup.bash"
  export ROS_DOMAIN_ID=231 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  export ASAN_OPTIONS=detect_leaks=0:abort_on_error=0 UBSAN_OPTIONS=print_stacktrace=1
  python3 "'"$HERE"'/tests/pty_regression.py" "'"$OUT"'" '"'$BIN_JSON'"' 2>&1 | tee "'"$OUT"'/console.log"
'
