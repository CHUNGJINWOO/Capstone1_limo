#!/usr/bin/env bash
# 전체 체인 장애 주입을 비특권 netns(loopback만)·격리 도메인 227에서 실행. 결과: <out>/result.json
set -eo pipefail
if [ "${1:-}" != "--inner" ]; then exec unshare -rn "$0" --inner "${1:-}"; fi
OUT="${2:-}"
source "$(dirname "$0")/../edge_gate/common.sh"
ip link set lo up
source "$WS/install/dist/setup.bash"
export ROS_DOMAIN_ID=227 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp CAPSTONE_PRIVATE_ROS_TEST=1
[ -z "$OUT" ] && OUT="$(mktemp -d)/chain"
python3 -u "$(dirname "$0")/edge_chain_contract.py" "$OUT"
