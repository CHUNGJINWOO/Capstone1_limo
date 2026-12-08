#!/usr/bin/env bash
set -euo pipefail
D="$1"; MODE="$2"; ROOT="$(cd "$(dirname "$0")" && pwd)"; mkdir "$D"; mkdir "$D/roslog"
export ROS_DOMAIN_ID=231 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOG_DIR="$D/roslog" PYTHONUNBUFFERED=1
[ "$(awk -F: 'NR>2 {gsub(/ /,"",$1);print $1}' /proc/self/net/dev)" = lo ]
if [ "$MODE" = shm ] || [ "$MODE" = shm_python ]; then export FASTRTPS_DEFAULT_PROFILES_FILE=/home/USER_NAME/school/2026-2/Capstone1_limo_distributed_20261126/scripts/distributed/transport/fastdds_shm_large.xml; fi
B="${XYZ_PROBE_BINARY:-$ROOT/build/xyz_probe}"
"$B" xyz > "$D/xyz.log" 2>&1 & XP=$!
"$B" sink > "$D/cpp.log" 2>&1 & CP=$!
PIDS="$XP $CP"; PP=''
cleanup(){ for p in $PIDS; do kill -INT "$p" 2>/dev/null || true; done; for p in $PIDS; do wait "$p" 2>/dev/null || true; done; }
trap cleanup EXIT
sleep 2
if [ "$MODE" = python ] || [ "$MODE" = shm_python ]; then python3 "$ROOT/../astra_validation_plan_20261126_C7d2/standalone_test/measure_depth.py" "$D" 23 > "$D/python.log" 2>&1 & PP=$!; PIDS="$PIDS $PP"; fi
"$B" producer > "$D/input.log" 2>&1 & GP=$!; PIDS="$PIDS $GP"
for i in $(seq 1 24); do
  date +%s.%N >> "$D/threads.log"
  for p in $PIDS; do ps -L -p "$p" -o pid,tid,pcpu,rss,comm --no-headers >> "$D/threads.log" 2>/dev/null || true; done
  sleep 1
done
