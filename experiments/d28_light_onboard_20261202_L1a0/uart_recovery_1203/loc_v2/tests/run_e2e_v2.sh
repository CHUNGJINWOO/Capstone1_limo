#!/usr/bin/env bash
# 격리 실행: 전용 net·mount 이름공간(loopback만), 새 /dev/shm. 실차·외부망에 닿지 않는다. 사용: run_recovery.sh <새 실행 이름>
set -euo pipefail
HERE="$(cd "$(dirname "$0")/../.." && pwd)"; ROOT="$(cd "$HERE/../../.." && pwd)"; OVL="$HERE/cand/overlay"; RUN="$HERE/loc_v2/runs/e2e_$1"
[ -x "$OVL/install/limo_base/lib/limo_base/limo_base" ] || { echo "후보 드라이버 빌드가 없음" >&2; exit 2; }
[ ! -e "$RUN" ] || { echo "이미 있음: $RUN" >&2; exit 2; }; mkdir -p "$RUN"
sha256sum "$HERE"/safety/*.py "$HERE/patch_driver.py" "$OVL/install/limo_base/lib/limo_base/limo_base" "$HERE/loc_v2/tests/e2e_localization_v2.py" "$HERE"/loc_v2/ekf_gate/*.py "$HERE"/ekf/*.yaml > "$RUN/inputs.sha256"
exec 9>/tmp/d5_vnet.lock
flock -w 10800 9 || { echo "잠금을 얻지 못함" >&2; exit 9; }
set +e
timeout --kill-after=10 330 unshare -Urnm bash -c '
    set -eo pipefail
    mount -t tmpfs -o mode=1777,size=64m tmpfs /dev/shm
    ip link set lo up
    ip link set lo multicast on
    export ROS_DOMAIN_ID=218 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    export ROS_LOG_DIR="$3/roslog" PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
    unset ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
    unset ROS_SECURITY_ENABLE ROS_SECURITY_STRATEGY ROS_SECURITY_KEYSTORE ROS_SECURITY_ENCLAVE_OVERRIDE
    source /opt/ros/humble/setup.bash
    source "$4/capstone_ws/install/limo_msgs/share/limo_msgs/local_setup.bash"
    source "$2/install/local_setup.bash"
    exec /usr/bin/python3 -s -u "$1/loc_v2/tests/e2e_localization_v2.py" "$2" "$3"
' uart1203 "$HERE" "$OVL" "$RUN" "$ROOT" 2>&1 | tee "$RUN/result.txt"
rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -a "$RUN/result.txt"; exit "$rc"
