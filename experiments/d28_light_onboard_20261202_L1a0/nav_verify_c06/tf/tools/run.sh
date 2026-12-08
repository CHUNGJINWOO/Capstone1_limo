#!/usr/bin/env bash
# 사용: tools/run.sh <새 실행 폴더(절대 경로)>. 시험 잠금 두 개(차례 대기), 전용 net·mount·ipc ns, 도메인 229, nice 19. LIMO 접속 없음.
set -u
HERE="$(cd "$(dirname "$0")/.." && pwd)"; ROOT="$(cd "$HERE/../../../.." && pwd)"; RUN="$1"
[ ! -e "$RUN" ] || { echo "이미 있음: $RUN" >&2; exit 2; }
exec flock -w 900 -o -E 75 /tmp/d5-testbench-1000.lock flock -w 60 -o -E 75 /tmp/d5_vnet.lock unshare -r -n -m -i bash -c 'ip link set lo up; ip link set lo multicast on 2>/dev/null; mount -t tmpfs -o size=256m tmpfs /dev/shm || exit 3; source /opt/ros/humble/setup.bash; source "$1/capstone_ws/install/setup.bash"; export ROS_LOCALHOST_ONLY=0 ROS_DOMAIN_ID=229 FASTRTPS_DEFAULT_PROFILES_FILE="$2/tools/udp_only.xml" PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR="$3.roslog" OPENBLAS_NUM_THREADS=1; unset ROS_SECURITY_ENABLE ROS_DISCOVERY_SERVER; exec nice -n 19 taskset -c 0-2 timeout -k 10 420 python3 -s -B "$2/nav_iso.py" "$3"' _ "$ROOT" "$HERE" "$RUN"
