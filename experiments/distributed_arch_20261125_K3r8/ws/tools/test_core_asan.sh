#!/usr/bin/env bash
# 같은 시험을 ASan+UBSan 빌드로 다시 실행 (별도 build_asan/install_asan, 일반 빌드와 섞지 않음).
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
export PYTHONNOUSERSITE=1
colcon build --base-paths src --build-base build_asan --install-base install_asan --packages-select limo_dist_msgs limo_dist_edge \
  --cmake-args -DEDGE_SANITIZE=ON --event-handlers console_direct- >/dev/null
ASAN_OPTIONS=detect_leaks=1:abort_on_error=1 UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 \
  ./build_asan/limo_dist_edge/test_edge_gate_core
