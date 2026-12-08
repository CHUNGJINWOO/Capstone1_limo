#!/usr/bin/env bash
# 기준 판정기(oracle) 빌드: ROS 없이 g++만 사용(순수 C++17 코어 + 시험 도구). 출력은 인자로 받은 폴더(기존 파일 덮어쓰기 금지).
# 사용: build_oracle.sh <출력 폴더(없거나 비어 있어야 함)>
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../../.." && pwd)"
OUT="${1:?출력 폴더 필요}"
if [ -e "$OUT/edge_gate_oracle" ]; then echo "$OUT/edge_gate_oracle 이미 존재 — 새 폴더를 쓰세요" >&2; exit 2; fi
mkdir -p "$OUT"
PKG="$ROOT/capstone_ws/src/limo_dist_edge"
g++ -std=c++17 -O1 -Wall -Wextra -Wpedantic -Wconversion -Werror \
  -I"$PKG/include" "$PKG/src/edge_gate_core.cpp" "$HERE/edge_gate_oracle.cpp" -o "$OUT/edge_gate_oracle"
sha256sum "$PKG/src/edge_gate_core.cpp" "$PKG/include/limo_dist_edge/edge_gate_core.hpp" "$OUT/edge_gate_oracle" > "$OUT/BUILD.sha256"
echo "built $OUT/edge_gate_oracle"
