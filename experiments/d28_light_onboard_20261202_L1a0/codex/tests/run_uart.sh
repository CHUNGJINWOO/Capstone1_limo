#!/usr/bin/env bash
set -euo pipefail
[[ ($# == 2 || ($# == 3 && $3 == --private)) && -d $1/install ]] || {
    echo "usage: $0 BUILD_DIR NEW_LOG_DIR [--private]" >&2
    exit 2
}
test_root=$(cd "$(dirname "$0")" && pwd)
mkdir -m 700 -- "$2"
# 공동 실행 잠금을 사용한다. SHM과 NIC는 새 이름공간에만 만든다.
if [[ ${3:-} == --private ]]; then
    # D28 공용 그래프/포트를 전혀 쓰지 않는 PTY만 낮은 우선순위의 단일 CPU에 고정한다.
    allowed=$(awk '/^Cpus_allowed_list:/ {print $2}' /proc/self/status)
    last_group=${allowed##*,}
    prefix=(nice -n 15 taskset -c "${last_group##*-}")
else
    prefix=(flock -w 180 -E 75 /tmp/d5_vnet.lock)
fi
exec "${prefix[@]}" timeout --kill-after=4 45 unshare -Urnm bash -c '
    set -eo pipefail
    mount -t tmpfs -o mode=1777,size=64m tmpfs /dev/shm
    ip link set lo up
    ip link set lo multicast on
    export ROS_DOMAIN_ID=216 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    export ROS_LOG_DIR="$3" PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
    unset ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
    unset ROS_SECURITY_ENABLE ROS_SECURITY_STRATEGY ROS_SECURITY_KEYSTORE ROS_SECURITY_ENCLAVE_OVERRIDE
    source /opt/ros/humble/setup.bash
    source "$1/../../../../capstone_ws/install/limo_msgs/share/limo_msgs/local_setup.bash"
    source "$2/install/setup.bash"
    exec /usr/bin/python3 "$1/uart_harness.py" "$2/install/limo_base/lib/limo_base/limo_base" "$3"
' c1-uart "$test_root" "$1" "$2"
