#!/usr/bin/env bash
# [Claude-05] 격리 netns(공용 시험 잠금) 안에서 정적 지도 NAV 모의 시험. 사용: run_nav_static.sh <새 이름> <nav2 yaml> <map.yaml>
set -eo pipefail
P="$(cd "$(dirname "$0")" && pwd)"; D28="$(cd "$P/../.." && pwd)"; ROOT="$(cd "$D28/../.." && pwd)"; RUN="$D28/runs/05_${1:?name}"
NAV2="$(cd "$(dirname "${2:?yaml}")" && pwd)/$(basename "$2")"; MAP="$(cd "$(dirname "${3:?map}")" && pwd)/$(basename "$3")"
[ ! -e "$RUN" ] || { echo "이미 있음: $RUN" >&2; exit 2; }; mkdir -p "$RUN/roslog"; cp "$NAV2" "$RUN/nav2_used.yaml"; cp "$MAP" "$RUN/map_used.yaml"
cp "$(dirname "$MAP")/map.pgm" "$RUN/map.pgm"
source /opt/ros/humble/setup.bash; source "$ROOT/capstone_ws/install/setup.bash"
python3 -s -B "$P/make_amcl_yaml.py" "$RUN/amcl.yaml"
export ROS_DOMAIN_ID=95 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR="$RUN/roslog" PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
export FASTRTPS_DEFAULT_PROFILES_FILE="$ROOT/experiments/d15_field_run_20261130_H1m7/candidate/central/fastdds_loopback.xml"
exec flock -w 400 /tmp/d5_vnet.lock unshare -rn sh -c 'ip link set lo up && ip link set lo multicast on || exit 9
  exec timeout -s INT ${D5_NAV_TIMEOUT:-600} python3 -s -u "$@"' sh "$P/nav_static_test.py" "$NAV2" "$RUN/map_used.yaml" "$RUN" "$D28"
