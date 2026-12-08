#!/usr/bin/env bash
# 기동 반복 시험. 조건: udp(기존 시험 구성: Fast DDS UDP 루프백만) | shm(Fast DDS 기본 SHM+UDP) | cyclone(CycloneDDS)
# 세 조건을 번갈아 실행해 시간대 부하 차이가 한 조건에 몰리지 않게 한다. 사용: run_trials.sh <새 접두어> <회수> [조건...]
set -eo pipefail
H="$(cd "$(dirname "$0")" && pwd)"; D28="$(cd "$H/.." && pwd)"; ROOT="$(cd "$D28/../.." && pwd)"; E="$D28/explore_fix_1203"; STACK="$E/stack"
P="${1:?prefix}"; N="${2:?count}"; shift 2; CONDS=("${@:-udp}")
source /opt/ros/humble/setup.bash; source "$ROOT/capstone_ws/install/setup.bash"; source "$E/overlay_base/install/local_setup.bash"
export D12_MAP=room D12_DEADBAND=0.2 ROS_DOMAIN_ID=97 PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
export D5_GAZEBO=1 D5_DEPTH=1 D5_SCAN_220=1 D5_GZ_NVIDIA=1 GZ_SPAWN="1.0,1.0,0.3" IGN_IP=127.0.0.1
for i in $(seq 1 "$N"); do for C in "${CONDS[@]}"; do
  RUN="$H/runs/${P}_${C}_$i"; [ ! -e "$RUN" ] || { echo "이미 있음: $RUN" >&2; exit 2; }; mkdir -p "$RUN/roslog"
  python3 -s -B "$E/gazebo/make_world.py" "$STACK/tests" 0.08 "$RUN/room.world"
  (
    export ROS_LOG_DIR="$RUN/roslog" GZ_WORLD="$RUN/room.world" IGN_PARTITION="d28s_${$}_${i}_$C"
    case "$C" in
      udp) export ROS_LOCALHOST_ONLY=1 FASTRTPS_DEFAULT_PROFILES_FILE="$ROOT/experiments/d15_field_run_20261130_H1m7/candidate/central/fastdds_loopback.xml" ;;
      shm) export ROS_LOCALHOST_ONLY=1; unset FASTRTPS_DEFAULT_PROFILES_FILE ;;      # 내장 SHM+UDP(루프백)
      cyclone) export ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; unset FASTRTPS_DEFAULT_PROFILES_FILE ;;
    esac
    flock -w 3600 /tmp/d5_vnet.lock unshare -rnm sh -c 'ip link set lo up && ip link set lo multicast on || exit 9
      mount -t tmpfs -o size=2g,mode=1777,nosuid,nodev d28s-shm /dev/shm || exit 9
      sleep 0 & probe=$!
      timeout -s INT -k 20 220 python3 -s -u -B "$0" "$1" "$2" "$3" 45; rc=$?
      kill -INT $probe 2>/dev/null; wait $probe 2>/dev/null; exit $rc' "$H/startup_trial.py" "$STACK" "$STACK/config/nav2_light_explore_A.yaml" "$RUN" 2>&1 | tail -1
  ) || echo "$RUN 비정상 종료"
done; done
