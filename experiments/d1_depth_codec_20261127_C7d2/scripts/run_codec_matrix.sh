#!/usr/bin/env bash
# H107 3개 bag × 7 코덱 × 3 pass 실행기. 동일 입력·동일 환경(코어 3 고정, 단일 스레드, 코덱 순서 회전)으로 순차 실행.
# 사용: source /opt/ros/humble/setup.bash; run_codec_matrix.sh <결과 폴더(새 경로)>
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; OUT=$1; mkdir "$OUT" || exit 2
F=/home/USER_NAME/school/2026-2/Capstone1_limo/local_data/raw_results/d1_depth_codec_20261127_C7d2/frames
{ date; lscpu | grep -E 'Model name|CPU\(s\)|max MHz'; cat /sys/devices/system/cpu/cpu3/cpufreq/scaling_governor 2>/dev/null; uptime; free -m | sed -n 2p; python3 -s -c 'import numpy,cv2,lz4;print("numpy",numpy.__version__,"cv2",cv2.__version__,"lz4",lz4.__version__)'; sha256sum $F/*.npz; } > "$OUT/environment.txt" 2>&1
ORDER=(raw rvl png1 png3 lz4 zstd1 zstd3)
for ds in chair_wardrobe_static_03 flat_floor_static_01 flat_floor_static_02; do
  for c in "${ORDER[@]}"; do
    taskset -c 3 python3 -s "$HERE/bench_codec_worker.py" "$F/$ds.npz" "$c" 3 > "$OUT/${ds}__${c}.json" 2> "$OUT/${ds}__${c}.err" || echo "FAIL $ds $c" >> "$OUT/failures.txt"
  done
  ORDER=("${ORDER[@]:1}" "${ORDER[0]}")   # 순서 회전(캐시·주파수 순서 편향 완화)
done
ls "$OUT" | wc -l
