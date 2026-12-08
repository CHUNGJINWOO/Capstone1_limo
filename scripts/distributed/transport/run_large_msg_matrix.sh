#!/usr/bin/env bash
# 큰 메시지 진단 행렬을 비특권 netns(loopback)·도메인 224에서 실행. 시스템 설정 변경 없음(Fast DDS XML은 프로세스 환경 변수로만 지정).
set -eo pipefail
if [ "${1:-}" != "--inner" ]; then exec unshare -rn "$0" --inner; fi
source "$(dirname "$0")/../edge_gate/common.sh"
ip link set lo up
source "$WS/install/dist/setup.bash"
export ROS_DOMAIN_ID=224 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
python3 -u "$(dirname "$0")/large_msg_matrix.py"
