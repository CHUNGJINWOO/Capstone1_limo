#!/usr/bin/env bash
# A5 검증을 격리 netns(loopback) + 전용 도메인에서 실행. 대조군(PYTHONNOUSERSITE 미설정)도 함께 기록한다.
set -eo pipefail
if [ "${1:-}" != "--inner" ]; then exec unshare -rn "$0" --inner; fi
ip link set lo up
set +u; source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=232 ROS_LOCALHOST_ONLY=1
echo "== control: without PYTHONNOUSERSITE (expected to fail on this laptop)"
env -u PYTHONNOUSERSITE python3 -c "import cv_bridge" 2>&1 | tail -1 || true
echo "== profile: PYTHONNOUSERSITE=1"
PYTHONNOUSERSITE=1 python3 "$(dirname "$0")/check_python_env.py"
