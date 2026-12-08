#!/usr/bin/env bash
# [Claude-06 사본: 후보·결과 경로만 이 폴더] [Claude-04] EKF 후보 시험 1건: 격리 user+net+mount+pid namespace(루프백 UDP만)에서 tf_audit·ingress·(어댑터·ekf_node)·입력기.
# 사용(공용 시험 잠금 안에서): run_scen.sh <새 이름> <on|off> <full|icp> <feeder 인자...>. 실패 기록도 지우지 않는다. LIMO·외부망에 닿지 않는다.
set -u
NAME="$1"; EKF="$2"; INPUTS="$3"; shift 3
HERE="$(cd "$(dirname "$0")" && pwd)"; ROOT="$(cd "$HERE/.." && pwd)"; REPO="$(cd "$ROOT/../../.." && pwd)"
OUT="$ROOT/runs/$NAME"; [ ! -e "$OUT" ] || { echo "이미 있는 이름 $NAME" >&2; exit 3; }; mkdir -p "$OUT"
if [ "${EKF_INNER:-0}" != 1 ]; then
  rmdir "$OUT"
  exec unshare -r -n -m -p -f --mount-proc env EKF_INNER=1 bash "$0" "$NAME" "$EKF" "$INPUTS" "$@"
fi
ip link set lo up || exit 5
mount --make-rprivate / && mount -t tmpfs -o size=512m ekf-shm /dev/shm || exit 5
[ "$(ls /sys/class/net 2>/dev/null | wc -l)" -ge 1 ] && [ "$(tail -n +3 /proc/net/dev | wc -l)" = 1 ] || { echo "격리 확인 실패" >&2; exit 5; }
C="$ROOT/cand/candidate/central"
set +u; source /opt/ros/humble/setup.bash; source "$REPO/capstone_ws/install/setup.bash"; set -u
export ROS_DOMAIN_ID=223 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE="$C/fastdds_loopback.xml" \
  ROS_LOG_DIR="$OUT/roslog" PYTHONDONTWRITEBYTECODE=1
SCAN_CORE="$REPO/experiments/overnight_integration_20261127_N9k3/deployed_reconstruct/src/limo_capstone/limo_capstone/scan_normalizer_core.py"
AUDIT="$REPO/local_data/temporary/d3_central_audit_20261127/repo/evidence/d3-final-runtime-verify--9030ee2e26fa42549d5d4a6d5743bcc5/build/tf_audit"
sha256sum "$C/central_ingress.py" "$C/ekf_adapter_core.py" "$C/ekf_input_adapter.py" "$C/ekf_$INPUTS.yaml" "$AUDIT" "$HERE/feeder.py" > "$OUT/inputs.sha256"
PIDS=()
bg() { local n="$1"; shift; "$@" > "$OUT/$n.log" 2>&1 & PIDS+=($!); eval "PID_$n=$!"; }
bg tf_audit "$AUDIT" --ros-args -p map_owner:=slam_toolbox
E=(); [ "$EKF" = on ] && E=(--ekf)
bg ingress python3 -s -B "$C/central_ingress.py" --mode distributed_mapping_locked --scan-core "$SCAN_CORE" "${E[@]}" --ros-args -p use_sim_time:=false -p enable_depth:=false
if [ "$EKF" = on ]; then
  bg adapter python3 -s -B "$C/ekf_input_adapter.py" --inputs "$INPUTS" --ros-args -p use_sim_time:=false
  bg ekf "$REPO/capstone_ws/install/robot_localization/lib/robot_localization/ekf_node" --ros-args -r __node:=ekf_filter_node \
    --params-file "$C/ekf_$INPUTS.yaml" -p use_sim_time:=false -r odometry/filtered:=/d5/ekf/odom
fi
K=()
if [ "$EKF" = on ] && printf '%s ' "$@" | grep -q ekfdeath; then K=(--kill-file "$OUT/kill.req")
  ( until [ -f "$OUT/kill.req" ]; do timeout 0.2 tail -f /dev/null; done; kill -KILL "$PID_ekf"; echo killed > "$OUT/killed" ) & fi
timeout 400 python3 -s -B "$HERE/feeder.py" "$@" "${K[@]}" --out "$OUT/result.json" > "$OUT/feeder.log" 2>&1; RC=$?
ps -eo pid,pcpu,rss,cmd > "$OUT/ps.txt"
alive=""; for p in "${PIDS[@]}"; do kill -0 "$p" 2>/dev/null && alive="$alive $p"; done
echo "feeder_rc=$RC alive_before_stop=$(echo $alive | wc -w)/${#PIDS[@]}" > "$OUT/summary.txt"
for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done; timeout 3 tail -f /dev/null; for p in "${PIDS[@]}"; do kill -KILL "$p" 2>/dev/null; done
tail -1 "$OUT/feeder.log"; cat "$OUT/summary.txt"; echo "SCEN_DONE $NAME rc=$RC"
