#!/usr/bin/env bash
# C++ 코어 gtest (ROS 노드 미실행). build.sh 이후.
set -eo pipefail
source "$(dirname "$0")/common.sh"
cd "$WS"
for t in build/dist/limo_dist_edge/test_edge_gate_core build/dist/limo_dist_edge/test_edge_gate_regression build/dist/limo_dist_edge/test_edge_gate_contract build/dist/limo_depth_codec/test_depth_codec; do
  if [ -x "$t" ]; then echo "== $t"; "$t"; fi
done
