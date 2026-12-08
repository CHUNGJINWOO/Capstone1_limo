#!/usr/bin/env bash
# 소켓·ROS 없이 계약 시험을 돌린다. 사용: tests/run.sh <fleet_control 경로> <unittest 모듈...>
# fleet_control 경로를 바꿔 기준(base)과 후보(candidate)를 같은 시험으로 비교한다.
set -eu
HERE=$(cd "$(dirname "$0")" && pwd)
FC=$(cd "$1" && pwd); shift
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$FC/server:$FC/agent/limo_robot_agent:$FC/rmf_adapter:$FC/tests:$HERE"
exec timeout 600 python3 -s -B -m unittest "$@"
