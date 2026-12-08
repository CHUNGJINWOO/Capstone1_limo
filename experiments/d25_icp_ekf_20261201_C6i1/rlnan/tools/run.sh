#!/usr/bin/env bash
# 사용: tools/run.sh <새 실행 이름>. 시험 잠금 두 개를 차례를 기다려 잡고(최대 25분), 전용 net·mount·ipc ns(루프백만, 전용 /dev/shm), nice 19.
set -u
cd "$(dirname "$0")/.."
NAME="$1"
[ ! -e "runs/$NAME" ] || { echo "이미 있음: runs/$NAME" >&2; exit 2; }
exec flock -w 1500 -o -E 75 /tmp/d5-testbench-1000.lock flock -w 60 -o -E 75 /tmp/d5_vnet.lock unshare -r -n -m -i bash -c 'ip link set lo up; mount -t tmpfs -o size=256m tmpfs /dev/shm || exit 3; source /opt/ros/humble/setup.bash; source "$1/../../capstone_ws/install/setup.bash" 2>/dev/null; export ROS_LOCALHOST_ONLY=0 ROS_DOMAIN_ID=232 FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/tools/udp_only.xml" PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR="$PWD/runs/'"$NAME"'.roslog"; unset ROS_SECURITY_ENABLE ROS_DISCOVERY_SERVER; exec nice -n 19 taskset -c 0-1 timeout -k 10 150 python3 -s -B rlnan.py "$2"' _ "$PWD/.." "$NAME"
