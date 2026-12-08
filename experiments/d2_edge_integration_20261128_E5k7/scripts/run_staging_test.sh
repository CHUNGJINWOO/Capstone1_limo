#!/usr/bin/env bash
# d2_central_staging_node 격리 시험 러너(비특권 netns, lo 만). 사용: run_staging_test.sh <새 출력 폴더>
set -eo pipefail
if [ "${1:-}" != "--inner" ]; then [ ! -e "$1" ] || { echo "출력 폴더 존재(덮어쓰기 금지)" >&2; exit 3; }; mkdir -p "$1"; exec unshare -rn "$0" --inner "$1"; fi
OUT="$2"; HERE="$(cd "$(dirname "$0")" && pwd)"; VN='/home/USER_NAME/school/2026-2/Capstone1_limo_distributed_20261126/scripts/distributed'; source "$VN/edge_gate/common.sh"; source "$WS/install/dist/setup.bash"
ip link set lo up; export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=1 PYTHONNOUSERSITE=1 T_OUT="$OUT"
export D3_DIR="$(ls -d /home/USER_NAME/school/2026-2/Capstone1_limo/local_data/temporary/d3_central_audit_20261127/repo/experiments/d3-central-mvp--*)"
{ echo "D3_DIR=$D3_DIR"; sha256sum "$D3_DIR/fastdds_shm_local.xml" "$HERE/d2_central_staging_node.py" "$HERE/d2_staging_guard.py" | cut -c1-16,65-; } > "$OUT/env.txt"
taskset -c "${TASKSET_CPUS:-12-23}" python3 -s -u "$HERE/test_staging_node.py" 2>&1 | tee "$OUT/test.log"; exit ${PIPESTATUS[0]}
