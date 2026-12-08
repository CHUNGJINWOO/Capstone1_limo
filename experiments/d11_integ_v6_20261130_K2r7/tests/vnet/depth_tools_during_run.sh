#!/usr/bin/env bash
# [12-01] 가상망의 실제 Central 그래프에 현장 도구를 붙여 확인한다: central_depth.sh filter → observe → check, central_record.sh.
# Central은 depth_obstacles 없이(Depth costmap 레이어 없이) 띄운다. 구독·필터만 하며 로봇을 움직이지 않는다.
# 사용: depth_tools_during_run.sh <새 run_id>
H=$(cd "$(dirname "$0")/../.." && pwd); ID=${1:?run_id}
D="$H/integ/logs/depthtools_vnet_20261201/$ID"; [ ! -e "$D" ] || { echo "이미 있음: $D" >&2; exit 3; }; mkdir -p "$D/central"
L="/tmp/d5-testbench-$(id -u).lock"; ( exec 7>>"$L"; flock -w 900 7 ) || { echo LOCK_BUSY; exit 75; }
D5_REAL_CAMERA=1 D5_SHM=1 D5_MOCK_BASE_Z=0.15 D5_MOCK_LASER_Z=-0.034 D5_MOCK_CAMERA_Z=0.04 D5_HOLD_S=90 \
  timeout 900 "$H/tests/vnet/run_vnet.sh" "$ID" scancm > "$D/vnet.log" 2>&1 & V=$!
GPID=""
for _ in $(seq 1 240); do
  kill -0 $V 2>/dev/null || break
  for p in $(pgrep -f 'bin/ros2 launch .*d5_central.launch.py.*run_dir:=' 2>/dev/null); do
    tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx "D5_RUN=$ID" && { GPID=$p; break; }
  done
  [ -n "$GPID" ] && break; sleep 0.5
done
if [ -z "$GPID" ]; then echo "central_graph 못 찾음" | tee "$D/watch.log"; wait $V; echo "vnet_rc=$?" >> "$D/watch.log"; exit 1; fi
echo "central_graph:$GPID" > "$D/central/pids.txt"; echo "graph pid=$GPID" > "$D/watch.log"; sleep 20
timeout -s INT -k 15 60 "$H/integ/field/central_depth.sh" "$D/central" "$H" filter > "$D/filter.log" 2>&1 & F=$!
sleep 6
timeout 25 "$H/integ/field/central_depth.sh" "$D/central" "$H" filter > "$D/filter_second.log" 2>&1; echo "second_filter_rc=$? (이미 실행 중이면 3)" >> "$D/watch.log"
timeout --foreground -s INT -k 15 20 "$H/integ/field/central_depth.sh" "$D/central" "$H" observe "$D/obs" > "$D/observe.log" 2>&1; echo "observe_rc=$?" >> "$D/watch.log"
timeout 60 "$H/integ/field/central_depth.sh" "$D/central" "$H" check "$D/check.json" 10 > "$D/check.log" 2>&1; echo "check_rc=$?" >> "$D/watch.log"
timeout 90 "$H/integ/field/central_record.sh" "$D/central" "$H" "$D/rec" --seconds 12 > "$D/record.log" 2>&1; echo "record_rc=$?" >> "$D/watch.log"
wait $F; echo "filter_rc=$? (timeout INT=124)" >> "$D/watch.log"
wait $V; echo "vnet_rc=$?" >> "$D/watch.log"
sleep 1; pgrep -af 'depth_obstacle_filter_node' | grep -v pgrep >> "$D/watch.log" || echo "남은 필터 없음(pgrep)" >> "$D/watch.log"
cat "$D/watch.log"
