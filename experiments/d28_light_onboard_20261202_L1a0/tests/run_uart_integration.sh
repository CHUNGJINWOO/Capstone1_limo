#!/usr/bin/env bash
# 격리 실행: 전용 net·mount 이름공간, 새 /dev/shm. 사용: run_uart_integration.sh <colcon 빌드 폴더> <새 실행 이름>
set -euo pipefail
HERE="$(cd "$(dirname "$0")/.." && pwd)"; ROOT="$(cd "$HERE/../.." && pwd)"; RUN="$HERE/runs/03_uart_$2"
[ -x "$1/install/limo_base/lib/limo_base/limo_base" ] || { echo "패치 드라이버 빌드가 없음: $1" >&2; exit 2; }
[ ! -e "$RUN" ] || { echo "이미 있음: $RUN" >&2; exit 2; }; mkdir -p "$RUN"
sha256sum "$HERE"/safety/*.py "$HERE/codex/limo_base_guarded_1202.patch" "$1/install/limo_base/lib/limo_base/limo_base" "$HERE/tests/${UART_SCRIPT:-uart_integration.py}" "$HERE/deploy/wheel_stop_check.py" > "$RUN/inputs.sha256"
UART_SCRIPT=${UART_SCRIPT:-uart_integration.py}; UART_TIMEOUT=${UART_TIMEOUT:-90}
set +e
timeout --kill-after=4 ${UART_TIMEOUT} unshare -Urnm bash -c '
    set -eo pipefail
    mount -t tmpfs -o mode=1777,size=64m tmpfs /dev/shm
    ip link set lo up
    ip link set lo multicast on
    export UART_SCRIPT="$5"; export ROS_DOMAIN_ID=216 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    export ROS_LOG_DIR="$3" PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
    unset ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
    unset ROS_SECURITY_ENABLE ROS_SECURITY_STRATEGY ROS_SECURITY_KEYSTORE ROS_SECURITY_ENCLAVE_OVERRIDE
    source /opt/ros/humble/setup.bash
    source "$4/capstone_ws/install/limo_msgs/share/limo_msgs/local_setup.bash"
    source "$2/install/setup.bash"
    exec /usr/bin/python3 -s -u "$1/tests/$UART_SCRIPT" "$2/install/limo_base/lib/limo_base/limo_base" "$3"
' c3-uart "$HERE" "$1" "$RUN" "$ROOT" "$UART_SCRIPT" 2>&1 | tee "$RUN/result.txt"
rc=${PIPESTATUS[0]}; echo "exit=$rc" | tee -a "$RUN/result.txt"; exit "$rc"
