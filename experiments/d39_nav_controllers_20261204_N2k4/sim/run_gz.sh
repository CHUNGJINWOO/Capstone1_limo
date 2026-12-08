#!/usr/bin/env bash
# [모의 전용] 격리 Gazebo 1회(전용 netns·/dev/shm·IGN partition, /tmp/d5_vnet.lock 을 이 실행 동안만 잡음). 실차·외부망에 닿지 않는다.
# 사용: run_gz.sh <새 실행 이름> <장면(scenes.py)> <config/sim 의 yaml 이름> <회전 불감대 rad/s>
set -eo pipefail
H="$(cd "$(dirname "$0")" && pwd)"; N="$(dirname "$H")"; ROOT="$(cd "$N/../.." && pwd)"
RUN="$N/runs/${1:?name}"; SCENE="${2:?scene}"; CFG="$N/config/sim/${3:?yaml}"; DB="${4:?deadband}"
[ -f "$CFG" ] || { echo "설정 없음: $CFG" >&2; exit 2; }
[ ! -e "$RUN" ] || { echo "이미 있음: $RUN" >&2; exit 2; }; mkdir -p "$RUN/roslog"; cp "$CFG" "$RUN/nav2_used.yaml"
sha256sum "$H"/stack/safety/*.py "$H/stack/launch/light_navigation.launch.py" "$CFG" "$H/gz_nav.py" "$H/scenes.py" > "$RUN/inputs.sha256"
source /opt/ros/humble/setup.bash; source "$ROOT/capstone_ws/install/setup.bash"
export D12_DEADBAND="$DB"; printf 'deadband=%s scene=%s cfg=%s\n' "$DB" "$SCENE" "$3" > "$RUN/env.txt"
SPAWN=$(cd "$H" && PYTHONDONTWRITEBYTECODE=1 python3 -s -B -c "import sys,scenes,pathlib; w,s,*_=scenes.SCENES[sys.argv[1]]; p=pathlib.Path(sys.argv[2]); scenes.write_world(w,p/'room.world'); scenes.write_map(w,p); print('%f,%f,%f'%s)" "$SCENE" "$RUN")
export ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR="$RUN/roslog" PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
export FASTRTPS_DEFAULT_PROFILES_FILE="$ROOT/experiments/d15_field_run_20261130_H1m7/candidate/central/fastdds_loopback.xml"
export D5_GAZEBO=1 D5_DEPTH=1 D5_SCAN_220=1 D5_GZ_NVIDIA="${D5_GZ_NVIDIA:-1}" GZ_WORLD="$RUN/room.world" GZ_SPAWN="$SPAWN"
export IGN_PARTITION="d39_$$" IGN_IP=127.0.0.1
exec flock -w 3600 /tmp/d5_vnet.lock unshare -rnm sh -c 'ip link set lo up && ip link set lo multicast on || exit 9
  mount -t tmpfs -o size=2g,mode=1777,nosuid,nodev d39gz-shm /dev/shm || exit 9
  sleep 0 & probe=$!
  date +%FT%T > "$2/lock_acquired.txt"
  timeout -s INT -k 20 420 python3 -s -B -u "$1" "$2" "$3" "$4"; rc=$?
  kill -INT $probe 2>/dev/null; wait $probe 2>/dev/null; exit $rc' d39 "$H/gz_nav.py" "$RUN" "$SCENE" "$CFG"
