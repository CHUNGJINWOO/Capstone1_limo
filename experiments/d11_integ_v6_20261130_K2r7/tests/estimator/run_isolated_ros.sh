#!/usr/bin/env bash
# [12-01] 추정기 시험을 격리 netns·전용 /dev/shm에서 실행한다(호스트 ROS 그래프와 분리). 사용: run_isolated_ros.sh <시험 .py> [인자...]
H=$(cd "$(dirname "$0")" && pwd)
exec unshare -rnm bash -c 'ip link set lo up; mount -t tmpfs tmpfs /dev/shm || exit 9
source /opt/ros/humble/setup.bash; source /home/USER_NAME/school/2026-2/Capstone1_limo/capstone_ws/install/setup.bash
export ROS_DOMAIN_ID=91 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=$(mktemp -d) PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
exec nice -n 10 taskset -c 0-7 python3 -s -B "$@"' _ "$@"
