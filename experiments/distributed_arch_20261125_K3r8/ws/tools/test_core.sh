#!/usr/bin/env bash
# 코어 상태기계 gtest (ROS 노드 미실행). build.sh 이후 실행.
set -eo pipefail
cd "$(dirname "$0")/.."
./build/limo_dist_edge/test_edge_gate_core
