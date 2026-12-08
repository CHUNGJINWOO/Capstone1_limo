#!/usr/bin/env bash
# 같은 gtest를 ASan+UBSan 빌드로 실행(별도 build/dist_asan).
set -eo pipefail
source "$(dirname "$0")/common.sh"
cd "$WS"
SEL=""; for p in $PKGS; do [ -d "src/$p" ] && SEL="$SEL $p"; done
colcon build --base-paths src --packages-select $SEL --build-base build/dist_asan --install-base install/dist_asan \
  --cmake-args -DEDGE_SANITIZE=ON -DCODEC_SANITIZE=ON --event-handlers console_direct- >/dev/null
export ASAN_OPTIONS=detect_leaks=1:abort_on_error=1 UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1
for t in build/dist_asan/limo_dist_edge/test_edge_gate_core build/dist_asan/limo_dist_edge/test_edge_gate_regression build/dist_asan/limo_dist_edge/test_edge_gate_contract build/dist_asan/limo_depth_codec/test_depth_codec; do
  if [ -x "$t" ]; then echo "== $t"; "$t"; fi
done
