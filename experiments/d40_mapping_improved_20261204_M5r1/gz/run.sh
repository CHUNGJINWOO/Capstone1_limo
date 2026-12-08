#!/usr/bin/env bash
# [d40] 격리 Gazebo 탐색 한 번(d28/explore_fix_1203/gazebo/run_cmp.sh 를 바탕). 실차·외부망에 닿지 않는다.
# 사용: run.sh <새 이름> <d34|improved|improved_rev> <room|floor> <불감대 rad/s> <최대 초>
#   d34 = 12-04 실차에서 쓴 구성(기존 Nav2 + 목표 유지 탐색기, 기존 회전 탈출)
set -eo pipefail
G="$(cd "$(dirname "$0")" && pwd)"; D40="$(dirname "$G")"; X="$(dirname "$D40")"; ROOT="$(dirname "$X")"
E="$X/d28_light_onboard_20261202_L1a0/explore_fix_1203"
RUN="$D40/runs/${1:?name}"; V="${2:?variant}"; MAP="${3:?map}"; DB="${4:?deadband}"; SEC="${5:?seconds}"
case "$V" in
  d34)          STACK="$E/stack"; NAV2="$STACK/config/nav2_light_rot_1202.yaml"; EXP="$STACK/config/explore_B.yaml"; EXTRA="" ;;
  improved)     STACK="$G/stack"; NAV2="$STACK/config_improved/nav2_light_improved.yaml"; EXP="$STACK/config_improved/explore_B.yaml"; EXTRA="" ;;
  improved_rev) STACK="$G/stack"; NAV2="$STACK/config_improved/nav2_light_improved.yaml"; EXP="$STACK/config_improved/explore_B.yaml"; EXTRA="allow_backoff:=true backoff_auto:=true" ;;
  *) echo "variant?" >&2; exit 2 ;;
esac
[ ! -e "$RUN" ] || { echo "이미 있음: $RUN" >&2; exit 2; }; mkdir -p "$RUN/roslog"; cp "$NAV2" "$RUN/nav2_used.yaml"; cp "$EXP" "$RUN/explore_used.yaml"
OVL="$E/overlay"
sha256sum "$OVL/install/explore_lite/lib/explore_lite/explore" "$NAV2" "$EXP" "$G/explore_cmp.py" "$STACK/safety/"*.py > "$RUN/inputs.sha256"
set +u; source /opt/ros/humble/setup.bash; source "$ROOT/capstone_ws/install/setup.bash"; source "$OVL/install/local_setup.bash"; set -u
export D12_MAP="$MAP" D12_DEADBAND="$DB" D40_EXTRA="$EXTRA" D40_GZSRC="$E/gazebo"
PYTHONDONTWRITEBYTECODE=1 python3 -s -B "$E/gazebo/make_world.py" "$STACK/tests" 0.08 "$RUN/room.world"
export ROS_DOMAIN_ID=95 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR="$RUN/roslog" PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
export FASTRTPS_DEFAULT_PROFILES_FILE="$ROOT/experiments/d15_field_run_20261130_H1m7/candidate/central/fastdds_loopback.xml"
export D5_GAZEBO=1 D5_DEPTH=1 D5_SCAN_220=1 D5_GZ_NVIDIA="${D5_GZ_NVIDIA:-1}" GZ_WORLD="$RUN/room.world" GZ_SPAWN="1.0,1.0,0.3"
export IGN_PARTITION="d40_$$" IGN_IP=127.0.0.1
exec flock -w 3600 /tmp/d5_vnet.lock unshare -rnm sh -c 'ip link set lo up && ip link set lo multicast on || exit 9
  mount -t tmpfs -o size=2g,mode=1777,nosuid,nodev d40gz-shm /dev/shm || exit 9
  sleep 0 & probe=$!
  timeout -s INT -k 20 "$6" python3 -s -u "$0" "$1" "$2" "$3" "$4" "$5"; rc=$?
  kill -INT $probe 2>/dev/null; wait $probe 2>/dev/null; exit $rc' "$G/explore_cmp.py" "$STACK" "$NAV2" "$EXP" "$RUN" "$SEC" "$((SEC + 220))"
