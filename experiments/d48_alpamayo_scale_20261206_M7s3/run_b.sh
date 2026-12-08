#!/usr/bin/env bash
# [d48] Phase 9: 기존 데이터(L 과 같은 660행)에 학습 범위만 바꾼 B 계열. 순차 실행, 실패한 run 도 남긴다.
cd "$(dirname "$0")"; X="$PWD"; ROOT="$(cd ../.. && pwd)"
source ../d45_alpamayo_train_20261205_T3k1/scripts/env.sh
C="$ROOT/local_data/d45_alpamayo_T3k1/limo1205_v2/cache"
run() { name="$1"; config="$2"; lr="$3"
  "$D45/venv/bin/python" -s -B "$X/train48.py" --config "$config" --lr "$lr" --run "$name" --train "$C/train_merged" --val "$C/val_merged" --steps 1000 > "$X/runs/$name.log" 2>&1
  echo "$name exit $? $(date +%T)"; tail -n 1 "$X/runs/$name.log"; }
run B1_A_lr3e-4 A 3e-4
run B2_D_lr3e-4 D 3e-4
run B3_F_lr3e-4 F 3e-4
run B3t_F_lr4e-5 F 4e-5
