#!/bin/bash
# [d48/6h] N1: 원래 L 과 같은 설정으로 seed 44, 45 를 학습한다(PLAN_N1.md). guard 가 멈추면 다음 seed 로 가지 않는다.
set -e
ROOT=/home/USER_NAME/school/2026-2/Capstone1_limo
source $ROOT/experiments/d45_alpamayo_train_20261205_T3k1/scripts/env.sh
HERE=$ROOT/experiments/d48_alpamayo_scale_20261206_M7s3/phase6h
C=$D45/limo1205_v2/cache
OUT=$ROOT/local_data/d48_alpamayo_scale_M7s3/phase6h/adapters
cd $D45_EXP/scripts
for SEED in 44 45; do
  test ! -e $HERE/runs/seed$SEED && test ! -e $OUT/seed$SEED
  D45_MINUTES=45 PYTHONUNBUFFERED=1 $UV_PROJECT_ENVIRONMENT/bin/python -s -B run_with_deadline.py train.py \
    --train $C/train_merged --val $C/val_merged --run $HERE/runs/seed$SEED --adapter-dir $OUT/seed$SEED \
    --steps 1000 --accum 4 --batch 1 --lr 3e-4 --warmup 10 --weight-decay 0.01 --rank 8 --seed $SEED \
    --eval-every 50 --save-every 50 > $HERE/runs/train_seed$SEED.log 2>&1
  grep -q "^end 1000 COMPLETED frozen_unchanged True" $HERE/runs/train_seed$SEED.log
  echo "seed $SEED done $(date '+%F %T')"
  sleep 20
done
