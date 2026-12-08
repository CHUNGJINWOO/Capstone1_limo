#!/usr/bin/env bash
# 사용: run_iso.sh <새 실행 폴더(절대 경로)> <global|seed|corridor>. 공용 시험 잠금 2개, 전용 net·mount·ipc ns, 도메인 230, nice 19. LIMO 접속 없음.
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"; ROOT="$(cd "$HERE/../../.." && pwd)"; RUN="$1"; PART="$2"
[ ! -e "$RUN" ] || { echo "이미 있음: $RUN" >&2; exit 2; }
exec flock -w 900 -o -E 75 /tmp/d5-testbench-1000.lock flock -w 400 -o -E 75 /tmp/d5_vnet.lock unshare -r -n -m -i bash -c 'ip link set lo up; ip link set lo multicast on 2>/dev/null; mount -t tmpfs -o size=256m tmpfs /dev/shm || exit 3; source /opt/ros/humble/setup.bash; export ROS_LOCALHOST_ONLY=0 ROS_DOMAIN_ID=230 FASTRTPS_DEFAULT_PROFILES_FILE="$1/udp_only.xml" PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR="$2.roslog" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1; unset ROS_SECURITY_ENABLE ROS_DISCOVERY_SERVER; exec nice -n 19 timeout -k 10 1500 python3 -s -B "$1/iso.py" "$2" "$3"' _ "$HERE" "$RUN" "$PART"
