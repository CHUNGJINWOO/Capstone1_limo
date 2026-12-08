#!/usr/bin/env bash
# [d46] 격리 실행: 도메인 73, 루프백만. 사용: run_mock.sh <before|cand> <시나리오> <max_cost> <confirm_s> <실행 이름>
set -o pipefail
R="$(cd "$(dirname "$0")/.." && pwd)"
case $1 in before) I=$R/before/install ;; cand) I=$R/explore_overlay/install ;; *) exit 2 ;; esac
source /opt/ros/humble/setup.bash; source "$I/local_setup.bash"
export ROS_DOMAIN_ID=73 ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1
timeout 120 /usr/bin/python3 -s -B "$R/tests/mock_explore_test.py" "$2" "$I/explore_lite/lib/explore_lite/explore" "$3" "$4" "$R/runs/$5.json" 2>"$R/runs/$5.err"
echo "exit=$?"
