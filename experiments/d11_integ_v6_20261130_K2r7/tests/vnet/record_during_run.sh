#!/usr/bin/env bash
# [12-01] 가상망 시험 1회 동안 현장 도구 integ/field/central_record.sh를 실제 Central 그래프에 붙여 본다(구독만).
# 사용: record_during_run.sh <새 run_id> [기록 초] [시나리오]   — 가상망 실행기를 띄우고, Central 그래프가 뜨면 그 pid로 pids.txt를 만들어 기록한다.
H=$(cd "$(dirname "$0")/../.." && pwd); ID=${1:?run_id}; SEC=${2:-25}; SCEN=${3:-depthreal}
D="$H/integ/logs/rosbag_vnet_20261201/$ID"; [ ! -e "$D" ] || { echo "이미 있음: $D" >&2; exit 3; }; mkdir -p "$D/central"
L="/tmp/d5-testbench-$(id -u).lock"; ( exec 7>>"$L"; flock -w 900 7 ) || { echo LOCK_BUSY; exit 75; }
D5_REAL_CAMERA=1 D5_SHM=1 timeout 900 "$H/tests/vnet/run_vnet.sh" "$ID" "$SCEN" > "$D/vnet.log" 2>&1 & V=$!
GPID=""
for _ in $(seq 1 240); do
  kill -0 $V 2>/dev/null || break
  # 격리 namespace 안에서 exec된 ros2 launch만 고른다(run_dir:= 는 run_isolated.sh가 안쪽에서 붙인다). 바깥 래퍼를 고르면 다른 그래프를 본다.
  for p in $(pgrep -f 'bin/ros2 launch .*d5_central.launch.py.*run_dir:=' 2>/dev/null); do
    tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx "D5_RUN=$ID" && { GPID=$p; break; }
  done
  [ -n "$GPID" ] && break; sleep 0.5
done
if [ -n "$GPID" ]; then
  echo "central_graph:$GPID" > "$D/central/pids.txt"; echo "graph pid=$GPID cmd=$(tr '\0' ' ' < /proc/$GPID/cmdline | head -c 200)" | tee "$D/watch.log"
  sleep 12
  timeout 120 "$H/integ/field/central_record.sh" "$D/central" "$H" "$D/rec" --seconds "$SEC" > "$D/record.log" 2>&1; echo "record_rc=$?" | tee -a "$D/watch.log"
else
  echo "central_graph 못 찾음 — 기록 안 함" | tee "$D/watch.log"
fi
wait $V; echo "vnet_rc=$?" | tee -a "$D/watch.log"
