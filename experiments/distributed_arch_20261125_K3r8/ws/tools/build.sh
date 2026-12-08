#!/usr/bin/env bash
# limo_dist_msgs + limo_dist_edge 빌드 (이 ws 안의 build/install/log에만 씀). -Werror는 CMakeLists에 있음.
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
export PYTHONNOUSERSITE=1   # ~/.local numpy 2.x가 ROS Python 도구와 충돌하지 않게(승인 항목 A5 방식, 전역 무변경)
colcon build --base-paths src --build-base build --install-base install --event-handlers console_direct-
