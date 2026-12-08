#!/usr/bin/env bash
# G2 의 단위·계약 시험을 배포본(fc_deployed)과 수정 후보(fc_candidate)에 같은 방식으로 실행한다(ROS 통신 격리 domain 233).
# 사용: run_tests.sh <fc_deployed|fc_candidate> <시험 파일...>
cd "$(dirname "$0")/$1/fleet_control" || exit 2; shift
export ROS_DOMAIN_ID=229 ROS_LOCALHOST_ONLY=1 ROS2CLI_NO_DAEMON=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
export PYTHONPATH=$PWD/agent/limo_robot_agent:$PWD/server:$PWD/tests:$PYTHONPATH
for t in "$@"; do
  out=$(cd tests && timeout 120 python3 -m pytest -q -p no:cacheprovider "$t" 2>&1 | tail -1); echo "$t :: $out"
done
