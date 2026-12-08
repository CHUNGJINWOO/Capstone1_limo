#!/usr/bin/env bash
# [EKF 분석] 1건: 격리 user+net+mount+ipc+pid namespace(루프백 UDP, 전용 /dev/shm)에서 ekf_node + feed.py. 실시간. 로봇·외부망 없음.
# 사용: run.sh <새 이름> <변형> <scenario.pkl 절대경로> <제한 s>
set -u
NAME="$1"; V="$2"; SC="$3"; T="$4"
HERE="$(cd "$(dirname "$0")" && pwd)"; ROOT="$(cd "$HERE/.." && pwd)"; REPO="$(cd "$ROOT/../../.." && pwd)"; OUT="$ROOT/runs/$NAME"
if [ "${EKF_INNER:-0}" != 1 ]; then
  [ ! -e "$OUT" ] || { echo "이미 있는 이름 $NAME" >&2; exit 3; }
  exec unshare -r -n -m -i -p -f --mount-proc env EKF_INNER=1 nice -n 15 taskset -c 0-7 bash "$0" "$@"
fi
mkdir -p "$OUT"
ip link set lo up || exit 5
mount --make-rprivate / && mount -t tmpfs -o size=256m ekf-shm /dev/shm || exit 5
[ "$(tail -n +3 /proc/net/dev | wc -l)" = 1 ] || { echo "격리 확인 실패" >&2; exit 5; }
set +u; source /opt/ros/humble/setup.bash; source "$REPO/capstone_ws/install/setup.bash"; set -u
export ROS_DOMAIN_ID=227 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE="$ROOT/src/fastdds_loopback.xml" ROS_LOG_DIR="$OUT/roslog" PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
sha256sum "$ROOT/src/ekf_var_$V.yaml" "$ROOT/src/ekf_adapter_core.py" "$HERE/feed.py" "$SC" > "$OUT/inputs.sha256"
"$REPO/capstone_ws/install/robot_localization/lib/robot_localization/ekf_node" --ros-args -r __node:=ekf_filter_node --params-file "$ROOT/src/ekf_var_$V.yaml" -p use_sim_time:=false -r odometry/filtered:=/d5/ekf/odom > "$OUT/ekf.log" 2>&1 &
EKF=$!
timeout -k 5 "$T" python3 -s -B "$HERE/feed.py" "$SC" "$V" "$OUT/result.pkl" > "$OUT/feed.log" 2>&1; RC=$?
kill -0 $EKF 2>/dev/null && echo "ekf_alive_at_end=1" >> "$OUT/feed.log" || echo "ekf_alive_at_end=0" >> "$OUT/feed.log"
kill -INT $EKF 2>/dev/null; timeout 3 tail -f /dev/null; kill -KILL $EKF 2>/dev/null
echo "$NAME rc=$RC $(grep -v '^\[' "$OUT/feed.log" | tr '\n' ' ' | cut -c1-260)"
