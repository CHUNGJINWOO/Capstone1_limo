#!/usr/bin/env bash
# 격리 복구 검증 실행기. 사용: map_restore_isolated.sh <store> <ckpt> --work-dir W --report-dir D --slam-params P
# 왜: 복구 검증의 slam_toolbox가 운영 SLAM·로봇의 ROS 그래프에 닿으면 안 된다. 비특권 user+net+mount+PID namespace에서
#     loopback만 올리고, Fast DDS 공유 메모리가 새지 않게 /dev/shm을 사설 tmpfs로 덮고, 환경 변수를 비운 뒤 전용 domain을 쓴다.
# Python 도구가 시작할 때 /proc 내용으로 같은 조건을 다시 확인하며, 하나라도 다르면 ROS를 불러오지 않고 종료 코드 3으로 끝난다.
# 이 스크립트는 ROS 런타임이다(2026-11-29 현재 실행 승인 전, 미검증).
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
if [ "${1:-}" != "--inner" ]; then
  exec unshare -rnmpf --mount-proc --kill-child bash "$HERE/$(basename "$0")" --inner "$@"
fi
shift
mount -t tmpfs -o size=1g,mode=1777,nosuid,nodev d5-restore-shm /dev/shm
ip link set lo up
exec env -i HOME="$HOME" PATH=/usr/sbin:/usr/bin:/sbin:/bin LANG=C.UTF-8 ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}" \
  bash -c 'set +u; source "$ROS_SETUP"; set -u
export ROS_DOMAIN_ID=231 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
ulimit -c 0
exec python3 -s -B "$0" restore "$@"' "$HERE/map_restore_tool.py" "$@"
