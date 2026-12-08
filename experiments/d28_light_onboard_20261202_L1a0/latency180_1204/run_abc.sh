#!/usr/bin/env bash
# [격리] 180 ms 지연 비교: cand(계측 없음) | trace(추적 드라이버) | udp(계측 없음 + Fast DDS UDP 루프백 전용). 번갈아 반복.
# 기존 복구 회귀(recovery_integration.py)를 부하로 쓴다. LIMO 접속 없음. 사용: run_abc.sh <새 실행 이름> <반복>
set -u
H="$(cd "$(dirname "$0")" && pwd)"; D28="$(dirname "$H")"; U="$D28/uart_recovery_1203"; ROOT="$(cd "$D28/../.." && pwd)"; RUN="$H/runs/$1"
mkdir "$RUN" || exit 2
sha256sum "$U"/cand/overlay/install/limo_base/lib/limo_base/limo_base "$H"/overlay_trace/install/limo_base/lib/limo_base/limo_base "$U"/tests/recovery_integration.py > "$RUN/inputs.sha256"
for i in $(seq 1 "${2:-4}"); do
  for v in cand trace udp; do
    D="$RUN/${v}_$i"; mkdir "$D"
    OVL="$U/cand/overlay"; [ $v = trace ] && OVL="$H/overlay_trace"
    PROF=""; [ $v = udp ] && PROF="$ROOT/experiments/d15_field_run_20261130_H1m7/candidate/central/fastdds_loopback.xml"
    flock -w 5400 /tmp/d5_vnet.lock bash -c 'uptime > "$1/load.txt"; timeout --kill-after=5 240 unshare -Urnm bash -c '\''
      set -eo pipefail
      mount -t tmpfs -o mode=1777,size=64m tmpfs /dev/shm; ip link set lo up; ip link set lo multicast on
      export ROS_DOMAIN_ID=217 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOG_DIR="$1/roslog" PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
      unset ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
      [ -n "$5" ] && export FASTRTPS_DEFAULT_PROFILES_FILE="$5"
      [ "$6" = trace ] && export LIMO_CMD_TRACE="$1/cmd_trace.txt"
      source /opt/ros/humble/setup.bash; source "$2/capstone_ws/install/limo_msgs/share/limo_msgs/local_setup.bash"; source "$3/install/local_setup.bash"
      exec /usr/bin/python3 -s -u "$4/tests/recovery_integration.py" "$3" "$1"
    '\'' x "$1" "$2" "$3" "$4" "$5" "$6" > "$1/result.txt" 2>&1; echo $? > "$1/rc"' y "$D" "$ROOT" "$OVL" "$U" "$PROF" "$v"
    age=$(grep -oE 'stamp_age_ms=[0-9.]+' "$D/driver_launch.log" 2>/dev/null | awk -F= '{n++; if($2>100)h++; if($2>m)m=$2} END{printf "n=%d max=%.1f over100=%d", n, m, h+0}')
    echo "${v}_$i rc=$(cat "$D/rc" 2>/dev/null) $age trace_lines=$(wc -l < "$D/cmd_trace.txt" 2>/dev/null || echo -) $(tail -1 "$D/result.txt" 2>/dev/null | cut -c1-100)" | tee -a "$RUN/summary.txt"
  done
done
