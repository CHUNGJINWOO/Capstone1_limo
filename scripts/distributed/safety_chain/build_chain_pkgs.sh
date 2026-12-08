#!/usr/bin/env bash
# 전체 안전 체인 시험용으로 기존 패키지(limo_capstone: Safety Gate, limo_robot_agent: Motion Watchdog)를 소스 변경 없이
# 격리 설치 공간(capstone_ws/install/dist)에 빌드한다. 실차·현장 설치본과 무관.
set -eo pipefail
source "$(dirname "$0")/../edge_gate/common.sh"
cd "$WS"
# 두 패키지 경로만 base-path로 준다: 같은 워크스페이스의 다른 의존 패키지(explore_lite 등)를 빌드하라고 요구하지 않게.
colcon build --base-paths src/limo_capstone ../fleet_control/agent/limo_robot_agent --packages-select limo_capstone limo_robot_agent \
  --build-base build/dist --install-base install/dist --event-handlers console_direct-
