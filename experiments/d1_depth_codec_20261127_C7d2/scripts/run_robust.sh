#!/usr/bin/env bash
# 견고성 시험 드라이버: 코덱마다 worker 를 실행하고, worker 가 죽으면(충돌) 그 시도 번호를 기록하고 다음부터 재개한다. 시도당 60 s 상한(timeout).
# 사용: source /opt/ros/humble/setup.bash; run_robust.sh <결과 폴더(새 경로)>
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; OUT=$1; mkdir "$OUT" || exit 2
F=/home/USER_NAME/school/2026-2/Capstone1_limo/local_data/raw_results/d1_depth_codec_20261127_C7d2/frames/flat_floor_static_01.npz
for c in raw rvl png1 png3 lz4 zstd1 zstd3; do
  start=0; : > "$OUT/$c.crashes"; n=0
  while :; do
    timeout 120 python3 -s "$HERE/robust_worker.py" "$F" "$c" "$OUT/$c.progress" "$start" > "$OUT/$c.part$n.json" 2> "$OUT/$c.part$n.err"; rc=$?
    if [ $rc -eq 0 ]; then break; fi
    last=$(cat "$OUT/$c.progress"); echo "rc=$rc case=$last" >> "$OUT/$c.crashes"; start=$((last + 1)); n=$((n + 1)); [ $n -gt 50 ] && break
  done
done
