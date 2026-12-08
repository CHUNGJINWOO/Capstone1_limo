#!/usr/bin/env bash
# Depth 압축/복원 노드 격리 ROS 2 시험: 비특권 netns(loopback만)에서 /limo(압축)·/central(복원) 두 프로세스 + 시험 클라이언트.
# 실제 네트워크로 패킷이 나가지 않는다. ROS_DOMAIN_ID 229 (예약 목록 밖, Fast DDS 상한 232 이하).
set -eo pipefail
if [ "${1:-}" != "--inner" ]; then exec unshare -rn "$0" --inner; fi
source "$(dirname "$0")/../edge_gate/common.sh"
ip link set lo up
source "$WS/install/dist/setup.bash"
export ROS_DOMAIN_ID=229 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# CODEC_FASTDDS_PROFILE=shm_large 이면 같은 호스트 대용량 전달용 SHM 16 MiB 프로파일 사용(진단 행렬로 원인 확인 — transport/README 참고)
if [ "${CODEC_FASTDDS_PROFILE:-}" = "shm_large" ]; then export FASTRTPS_DEFAULT_PROFILES_FILE="$(dirname "$0")/../transport/fastdds_shm_large.xml"; fi
BIN="$WS/install/dist/limo_depth_codec/lib/limo_depth_codec/depth_codec"
LOG=$(mktemp -d)
"$BIN" --ros-args -r __ns:=/limo -r __node:=depth_compressor -p mode:=compress -p codec:=rvl > "$LOG/comp.log" 2>&1 &
P1=$!
"$BIN" --ros-args -r __ns:=/central -r __node:=depth_decompressor -p mode:=decompress -r depth/ldc:=/limo/depth/ldc \
  -p max_raw_bytes:=8388608 > "$LOG/decomp.log" 2>&1 &
P2=$!
cleanup() {
  kill -INT $P1 $P2 2>/dev/null || true
  for _ in $(seq 1 30); do kill -0 $P1 2>/dev/null || kill -0 $P2 2>/dev/null || break; sleep 0.1; done
  kill -KILL $P1 $P2 2>/dev/null || true
  echo "--- compressor log ---"; tail -5 "$LOG/comp.log"; echo "--- decompressor log ---"; tail -5 "$LOG/decomp.log"; rm -rf "$LOG"
}
trap cleanup EXIT
sleep 1.5
set +e
LDC_BUILD_DIR="$WS/build/dist/pyrvl" python3 -u "$WS/src/limo_depth_codec/scripts/isolated_codec_client.py"
exit $?
