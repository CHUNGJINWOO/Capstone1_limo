#!/usr/bin/env bash
# 사용(stall_eval 에서): tools/netns.sh <이름> <제한s> <python 파일> <인자...>  — 전용 net·mount·ipc ns(외부 통신 없음, 전용 /dev/shm — r4 까지는 /dev/shm 공유였고 SHM 포트 잠금 오류 뒤 멈춤), nice 15, CPU 0-3(실차 시험 우선 자원 조건), 콘솔 runs/<이름>.console
set -u
cd "$(dirname "$0")/.."
NAME="$1"; T="$2"; shift 2
LOG="runs/$NAME.console"; [ ! -e "$LOG" ] || { echo "이미 있음: $LOG" >&2; exit 2; }
unshare -r -n -m -i bash -c 'ip link set lo up; mount -t tmpfs -o size=1g tmpfs /dev/shm || exit 3; source /opt/ros/humble/setup.bash; export ROS_LOCALHOST_ONLY=0 ROS_DOMAIN_ID=231 FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/tools/udp_only.xml" PYTHONFAULTHANDLER=1 PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 RCUTILS_LOGGING_USE_STDOUT=0 ROS_LOG_DIR="$PWD/runs/'"$NAME"'.roslog"; exec nice -n 15 taskset -c 0-3 timeout -k 10 '"$T"' python3 -s -B "$@"' _ "$@" > "$LOG" 2> "runs/$NAME.err"
rc=$?; echo "rc=$rc"; exit $rc
