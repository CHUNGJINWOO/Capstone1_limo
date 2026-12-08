#!/usr/bin/env bash
# 격리 Gazebo 1회(전용 netns·/dev/shm·IGN partition, /tmp/d5_vnet.lock). 사용: run_gz.sh <새 이름> <auto|off|stop|solo|solostop> <상자 앞면 m>
set -eo pipefail
H="$(cd "$(dirname "$0")" && pwd)"; N="$(dirname "$H")"; ROOT="$(cd "$N/../.." && pwd)"
E="$ROOT/experiments/d28_light_onboard_20261202_L1a0/explore_fix_1203"
RUN="$N/runs/gz_${1:?name}"; MODE="${2:?mode}"; FACE="${3:?face}"
[ ! -e "$RUN" ] || { echo "이미 있음: $RUN" >&2; exit 2; }; mkdir -p "$RUN/roslog"
STACK="$H/stack"; NAV2="$STACK/config/nav2_light_rot_1202.yaml"; cp "$NAV2" "$RUN/nav2_used.yaml"
sha256sum "$STACK"/safety/*.py "$STACK/launch/light_mapping.launch.py" "$NAV2" "$H/gz_backoff.py" > "$RUN/inputs.sha256"
source /opt/ros/humble/setup.bash; source "$ROOT/capstone_ws/install/setup.bash"; source "$E/overlay_base/install/local_setup.bash"
export D12_MAP=room D12_DEADBAND="${D12_DEADBAND:-0.2}"; echo "deadband=$D12_DEADBAND" > "$RUN/env.txt"
python3 -s -B "$E/gazebo/make_world.py" "$STACK/tests" 0.08 "$RUN/room.world"
export ROS_DOMAIN_ID=95 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR="$RUN/roslog" PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
export FASTRTPS_DEFAULT_PROFILES_FILE="$ROOT/experiments/d15_field_run_20261130_H1m7/candidate/central/fastdds_loopback.xml"
export D5_GAZEBO=1 D5_DEPTH=1 D5_SCAN_220=1 D5_GZ_NVIDIA="${D5_GZ_NVIDIA:-1}" GZ_WORLD="$RUN/room.world" GZ_SPAWN="1.0,1.0,0.0"
export IGN_PARTITION="d33_$$" IGN_IP=127.0.0.1
exec flock -w 900 /tmp/d5_vnet.lock unshare -rnm sh -c 'ip link set lo up && ip link set lo multicast on || exit 9
  mount -t tmpfs -o size=2g,mode=1777,nosuid,nodev d33gz-shm /dev/shm || exit 9
  sleep 0 & probe=$!
  timeout -s INT -k 20 330 python3 -s -u "$0" "$1" "$2" "$3" "$4" "$5"; rc=$?
  kill -INT $probe 2>/dev/null; wait $probe 2>/dev/null; exit $rc' "$H/gz_backoff.py" "$STACK" "$NAV2" "$RUN" "$MODE" "$FACE"
