#!/usr/bin/env bash
# [노트북] 기록을 격리 이름공간에서 재생해 새 DB·2D 점유격자를 만든다. RTAB-Map 은 시스템 설치본 또는 local_data/pkg_1204.
# 사용: replay_offline.sh <bag 폴더가 든 기록 폴더> <새 결과 폴더> <배포 묶음 폴더(기록용)> [재생 속도, 기본 0.5]
# 환경: ODOM=ekf|vo(기본 ekf)  ODOM_TOPIC=/odometry/filtered  USE_SCAN=true|false
#       INPUT=rec(record.sh 형식, 기본) | raw(실차 bag: 압축 컬러 + 원본 깊이)
set -eo pipefail
H="$(cd "$(dirname "$0")" && pwd)"; IN="$(realpath "$1")"; OUT="$2"; BUNDLE="$(realpath "$3")"; RATE="${4:-0.5}"
export ODOM="${ODOM:-ekf}" ODOM_TOPIC="${ODOM_TOPIC:-/odometry/filtered}" USE_SCAN="${USE_SCAN:-true}" INPUT="${INPUT:-rec}"
[ -d "$IN/bag" ] || { echo "bag 폴더가 없음" >&2; exit 2; }
source "$H/rtab_env.sh"
ros2 pkg prefix rtabmap_slam >/dev/null 2>&1 || { echo "RTAB-Map 이 없음(local_data/pkg_1204 또는 설치 필요)" >&2; exit 3; }
[ ! -e "$OUT" ] || { echo "이미 있음: $OUT" >&2; exit 2; }; mkdir -p "$OUT/roslog" "$OUT/home"; OUT="$(realpath "$OUT")"
{ echo "in=$IN"; echo "bundle=$BUNDLE"; echo "rate=$RATE odom=$ODOM odom_topic=$ODOM_TOPIC use_scan=$USE_SCAN input=$INPUT"
  echo "rtabmap=$(ros2 pkg prefix rtabmap_slam)"; } > "$OUT/inputs.txt"
exec 8>>/tmp/d5_vnet.lock; flock -w "${LOCK_WAIT:-3600}" 8 || exit 75
unshare -rnm bash -c '
  set -eo pipefail
  ip link set lo up; ip link set lo multicast on; mount -t tmpfs tmpfs /dev/shm
  H="$0"; IN="$1"; OUT="$2"
  export ROS_DOMAIN_ID=98 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR="$OUT/roslog" HOME="$OUT/home" PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1
  source "$H/rtab_env.sh"
  DROP=""; [ "$ODOM" = vo ] && DROP="--drop-odom-tf"
  REMAP="/tf:=/tf_bag"; [ "$INPUT" = raw ] && REMAP="$REMAP /camera/color/image_raw/compressed:=/rec/rgb/compressed"
  setsid python3 -s -B "$H/record_relay.py" restore $DROP > "$OUT/restore.log" 2>&1 & R=$!
  mkdir -p "$OUT/home/.ros"
  setsid ros2 launch "$H/../profile/rtabmap_offline.launch.py" db:="$OUT/rtabmap.db" odom:="$ODOM" odom_topic:="$ODOM_TOPIC" use_scan:="$USE_SCAN" > "$OUT/rtabmap.log" 2>&1 & L=$!
  sleep 8
  python3 -s -B "$H/traj_recorder.py" "$OUT/traj" "$ODOM_TOPIC" > "$OUT/traj.log" 2>&1 & T=$!
  sleep 2
  ros2 bag play "$IN/bag" --clock 100 -r "$3" --qos-profile-overrides-path "$H/qos_reliable.yaml" --remap $REMAP > "$OUT/play.log" 2>&1
  sleep 10
  kill -INT $T || true; wait $T || true
  kill -INT -- -$L; wait $L || true; kill -INT -- -$R || true
' "$H" "$IN" "$OUT" "$RATE"
[ -s "$OUT/rtabmap.db" ] || { echo "FAIL DB 가 만들어지지 않음" >&2; exit 4; }
[ -s "$OUT/traj/grid.pgm" ] && echo "GRID $OUT/traj/grid.pgm" || echo "GRID_FAIL 점유격자를 받지 못함"
echo "REPLAY_DONE $OUT  (3D 점군: tools/export.sh $OUT/rtabmap.db $OUT/export)"
