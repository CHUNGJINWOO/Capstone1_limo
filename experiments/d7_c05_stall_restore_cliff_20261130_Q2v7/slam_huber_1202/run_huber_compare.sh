#!/usr/bin/env bash
# [Claude-05 12-01] HuberLoss 비교(아직 실행하지 않음). 실차 시험 종료 알림 뒤에만. 같은 입력, 설정 한 줄만 다름.
# 반복: 기준 + 처리 스캔 1개 제거(drop1, drop2) = 설정당 3조건. SLAM이 스캔 하나에 0.3~0.6 m 민감하므로, 설정 차이가 같은 설정 안의
# 조건 간 차이보다 크지 않으면 '효과 확인 안 됨'으로 적는다.  사용: run_huber_compare.sh <rosbag 폴더> <새 출력 폴더>
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"; R="$HERE/../slam_delay_replay_1201"; ISO="$HERE/../viscol_gz_20261201/candidate/central/run_isolated.sh"
B="$(realpath "$1")"; OUT="$2"; [ ! -e "$OUT" ] || { echo "이미 있음: $OUT" >&2; exit 3; }; mkdir -p "$OUT"; OUT="$(realpath "$OUT")"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
for cfg in none huber; do
  W="$OUT/work_$cfg"; mkdir -p "$W"; cp "$R/replay.py" "$R/inner.sh" "$W/"; cp "$HERE/slam_params_$cfg.yaml" "$W/slam_params.yaml"
  # drop1·drop2는 같은 설정의 base 결과(out/base1)를 읽어 버릴 스캔을 고른다.
  timeout 420 nice -n 19 bash "$ISO" "sdh_${cfg}_base_$$" bash "$W/inner.sh" "$B" "$W/out/base1" base 2 300 > "$W/base.log" 2>&1
  for c in drop1 drop2; do timeout 420 nice -n 19 bash "$ISO" "sdh_${cfg}_${c}_$$" bash "$W/inner.sh" "$B" "$W/out/$c" "$c" 2 300 > "$W/$c.log" 2>&1; done
  nice -n 19 python3 -s -B "$R/compare.py" "$W/out/base1" "$W/out/drop1" "$W/out/drop2" > "$OUT/compare_within_$cfg.jsonl"
done
nice -n 19 python3 -s -B "$R/compare.py" "$OUT/work_none/out/base1" "$OUT/work_huber/out/base1" "$OUT/work_huber/out/drop1" "$OUT/work_huber/out/drop2" > "$OUT/compare_across.jsonl"
echo HUBER_COMPARE_DONE "$OUT"
