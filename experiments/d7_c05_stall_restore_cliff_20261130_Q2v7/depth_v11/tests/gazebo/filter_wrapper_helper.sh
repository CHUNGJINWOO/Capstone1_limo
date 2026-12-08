#!/usr/bin/env bash
# [Claude-05 2026-12-01] SIMULATION 시험 전용: 실행 중인 Gazebo Central namespace에 central_depth.sh filter를 붙인다.
# 사용: filter_wrapper_helper.sh <depth_v11 경로> <run_id>. Central launch가 끝나면 필터를 SIGINT로 끝내고 남은 것을 보고한다.
set -u
V="$1"; ID="$2"; OUT="$V/runs/$ID"; DIR="$V/console/$ID/wrapper"; PAT="ros2 launch $V/candidate/launch/d5_central.launch.py"
for i in $(seq 1 1800); do P="$(pgrep -o -f "$PAT" || true)"; [ -n "$P" ] && break; sleep 0.5; done
[ -n "${P:-}" ] || { echo "central launch를 찾지 못함"; exit 1; }
sleep 3; mkdir -p "$DIR"; echo "central_graph:$P" > "$DIR/pids.txt"
CENTRAL_DEPTH_SIM=true setsid "$V/candidate/central/central_depth.sh" "$DIR" "$V" filter > "$DIR/filter.log" 2>&1 & W=$!
echo "wrapper pid $W central $P"
while kill -0 "$P" 2>/dev/null; do kill -0 "$W" 2>/dev/null || { echo "필터가 먼저 끝남"; break; }; sleep 1; done
kill -INT -- -"$W" 2>/dev/null; for i in $(seq 1 20); do kill -0 "$W" 2>/dev/null || break; sleep 0.5; done; kill -KILL -- -"$W" 2>/dev/null
sleep 1; echo "filter_left=$(pgrep -f 'lib/limo_depth_obstacles/depth_obstacle_filter_node' | wc -l)"; grep -c . "$DIR/filter.log"; grep -m1 -o "initialized.*" "$DIR/filter.log"
