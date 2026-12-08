#!/usr/bin/env bash
# C++ LDC1(ldc_tool) ↔ Python LDC1(depthcodec.py) 양방향 비트 일치 검사. build.sh 이후 실행.
set -eo pipefail
source "$(dirname "$0")/../edge_gate/common.sh"
cd "$WS"
LDC_BUILD_DIR="$WS/build/dist/pyrvl" python3 src/limo_depth_codec/scripts/interop_check.py build/dist/limo_depth_codec/ldc_tool
