#!/usr/bin/env bash
# [Claude-05] Gazebo(모의) 목표 주행. 격리 netns·전용 /dev/shm·IGN partition. 사용: run_gz_course.sh <새 이름> <stack> <nav2 yaml> <낮은 상자 높이 m>
set -eo pipefail
P="$(cd "$(dirname "$0")/.." && pwd)"; D28="$(cd "$P/.." && pwd)"; ROOT="$(cd "$D28/../.." && pwd)"; RUN="$D28/runs/05_${1:?name}"
STACK="$(cd "${2:?stack}" && pwd)"; NAV2="$(cd "$(dirname "${3:?yaml}")" && pwd)/$(basename "$3")"; H="${4:?height}"
[ ! -e "$RUN" ] || { echo "이미 있음: $RUN" >&2; exit 2; }; mkdir -p "$RUN/roslog"; cp "$NAV2" "$RUN/nav2_used.yaml"
source /opt/ros/humble/setup.bash; source "$ROOT/capstone_ws/install/setup.bash"
python3 -s -B "$P/gazebo/make_world.py" "$STACK/tests" "$H" "$RUN/room.world"
export ROS_DOMAIN_ID=95 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR="$RUN/roslog" PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
export FASTRTPS_DEFAULT_PROFILES_FILE="$ROOT/experiments/d15_field_run_20261130_H1m7/candidate/central/fastdds_loopback.xml"
export D5_GAZEBO=1 D5_DEPTH=1 D5_SCAN_220=1 D5_GZ_NVIDIA="${D5_GZ_NVIDIA:-1}" GZ_WORLD="$RUN/room.world" GZ_SPAWN="1.0,1.0,0.3"
export IGN_PARTITION="d5l_$$" IGN_IP=127.0.0.1
exec flock -w 300 /tmp/d5_vnet.lock unshare -rnm sh -c 'ip link set lo up && ip link set lo multicast on || exit 9
  mount -t tmpfs -o size=2g,mode=1777,nosuid,nodev d5gz-shm /dev/shm || exit 9
  python3 -s -u "$4" "$3" > "$3/probe.log" 2>&1 & probe=$!
  timeout -s INT 480 python3 -s -u "$0" "$1" "$2" "$3"; rc=$?
  kill -INT $probe 2>/dev/null; wait $probe 2>/dev/null; exit $rc' "$P/tests/goal_course.py" "$STACK" "$NAV2" "$RUN" "$P/tests/probe_box.py"
