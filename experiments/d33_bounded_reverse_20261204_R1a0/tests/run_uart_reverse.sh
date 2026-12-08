#!/usr/bin/env bash
# 격리 실행(전용 net·mount 이름공간, 새 /dev/shm). 사용: run_uart_reverse.sh <colcon 빌드 폴더> <새 실행 이름>
set -euo pipefail
HERE="$(cd "$(dirname "$0")/.." && pwd)"; ROOT="$(cd "$HERE/../.." && pwd)"; B="$(realpath "$1")"; RUN="$HERE/runs/uart_$2"
BIN="$B/install/limo_base/lib/limo_base/limo_base"
[ -x "$BIN" ] || { echo "드라이버 빌드가 없음: $BIN" >&2; exit 2; }
[ ! -e "$RUN" ] || { echo "이미 있음: $RUN" >&2; exit 2; }; mkdir -p "$RUN"
sha256sum "$HERE"/cand/safety/*.py "$HERE"/cand/limo_base/src/*.cpp "$HERE"/cand/limo_base/include/limo_base/command_guard.h "$BIN" "$HERE/tests/uart_reverse.py" > "$RUN/inputs.sha256"
exec 8>>/tmp/d5_vnet.lock; flock -w 600 8 || { echo VNET_LOCK_BUSY; exit 75; }
set +e
timeout --kill-after=4 240 unshare -Urnm bash -c '
    set -eo pipefail
    mount -t tmpfs -o mode=1777,size=64m tmpfs /dev/shm
    ip link set lo up; ip link set lo multicast on
    export ROS_DOMAIN_ID=217 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOG_DIR="$3" PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
    unset ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE ROS_SECURITY_ENABLE ROS_SECURITY_STRATEGY ROS_SECURITY_KEYSTORE ROS_SECURITY_ENCLAVE_OVERRIDE
    source /opt/ros/humble/setup.bash
    source "$4/capstone_ws/install/limo_msgs/share/limo_msgs/local_setup.bash"
    source "$2/install/setup.bash"
    exec /usr/bin/python3 -s -u "$1/tests/uart_reverse.py" "$2/install/limo_base/lib/limo_base/limo_base" "$3"
' d33-uart "$HERE" "$B" "$RUN" "$ROOT" 2>&1 | tee "$RUN/result.txt"
rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -a "$RUN/result.txt"; exit "$rc"
