#!/usr/bin/env bash
# run_isolated.sh 안(lo 전용 netns)에서 실행: slam_toolbox + 재생기. 인자: <bag> <out> <cond> <rate> <seconds> (마지막 run_dir:=…는 무시)
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
ip -o link show | grep -qvE ": lo:" && { echo "격리 아님(lo 외 인터페이스)"; exit 3; }
setsid env --default-signal=INT,TERM nice -n 19 /opt/ros/humble/lib/slam_toolbox/async_slam_toolbox_node --ros-args -r __node:=slam_toolbox \
  --params-file "$HERE/slam_params.yaml" -p use_sim_time:=true > "$2.slam.log" 2>&1 &
S=$!
timeout 400 nice -n 19 python3 -s -B "$HERE/replay.py" "$1" "$2" --cond "$3" --rate "$4" --seconds "$5"; RC=$?
kill -INT -- -$S 2>/dev/null; for i in $(seq 1 40); do kill -0 $S 2>/dev/null || break; sleep 0.25; done
kill -0 $S 2>/dev/null && { echo "SLAM_FORCED_KILL"; kill -KILL -- -$S 2>/dev/null; }
exit $RC
