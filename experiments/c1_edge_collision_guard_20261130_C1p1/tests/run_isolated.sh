#!/usr/bin/env bash
# 이 스크립트는 기존 공유 실험 잠금을 지키며 별도 사용자·네트워크 이름공간만 사용한다.
set -euo pipefail
if [[ $# -lt 3 || $# -gt 4 || ! -d $1/install || ! $3 =~ ^[1-9][0-9]{0,3}$ || ( $# == 4 && $4 != --gazebo ) ]]; then
    echo "Usage: $0 BUILD_DIR NEW_LOG_DIR DURATION_SECONDS [--gazebo]" >&2
    exit 2
fi
c1_root=$(cd -- "$(dirname -- "$0")" && pwd)
mkdir -m 700 -- "$2"
echo "공용 ROS 시험 잠금 대기 (최대 300초)"
exec flock -w 300 -E 75 "/tmp/d5-testbench-$(id -u).lock" \
    timeout --kill-after=5 "$(( $3 + 50 ))" unshare -Urnm bash -c '
    set -euo pipefail
    c1_root=$1
    shift
    # 이 셸은 unshare가 성공한 뒤에만 실행된다. 마운트와 lo 설정은 호스트에 전파되지 않는다.
    mount -t tmpfs -o mode=1777,size=128m tmpfs /dev/shm
    ip link set lo up
    ip -br link
    export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=216 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    export ROS_LOG_DIR="$2" PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
    unset ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
    unset RMW_FASTRTPS_USE_QOS_FROM_XML CYCLONEDDS_URI
    unset ROS_SECURITY_ENABLE ROS_SECURITY_STRATEGY ROS_SECURITY_KEYSTORE ROS_SECURITY_ENCLAVE_OVERRIDE
    set +u
    source /opt/ros/humble/setup.bash
    source "$1/install/setup.bash"
    set -u
    if [[ ${4:-} == --gazebo ]]; then
        exec /usr/bin/python3 "$c1_root/gazebo_scan.py" "$2"
    fi
    guard="$1/install/limo_c1_experiment/lib/limo_c1_experiment/c1_node"
    exec /usr/bin/python3 "$c1_root/isolated_ros.py" --guard "$guard" --log-dir "$2" --duration "$3"
    ' c1_test "$c1_root" "$@"
