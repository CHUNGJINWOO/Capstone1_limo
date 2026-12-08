# [d45] 비교 평가: 같은 캐시 입력·같은 seed로 B0 / P(공개) / S(Gazebo) / PS(결합) -> 다중 경로 선별 -> 전체 모델 재적재
set -e
PY=$UV_PROJECT_ENVIRONMENT/bin/python
cd $D45_EXP/scripts
P=$D45/adapters/pilot_lr3e-4/adapter_step00300.safetensors
S=$D45/adapters/arm_gz/adapter_step00600.safetensors
PS=$($PY select.py $D45_EXP/runs/arm_ps $D45/adapters/arm_ps 2>/dev/null | head -1)
BAG=$D45/../d44_alpamayo_A7r1/limo/bag_extract2.json
echo "PS=$PS"
PYTHONUNBUFFERED=1 timeout 2400 $PY evaluate.py $D45_EXP/runs/eval_main.jsonl --set val=$D45/cache/val --set test=$D45/cache/test --set gz_val=$D45/cache/gz_val --set limo_single=$D45/cache/limo_single --set limo_episode=$D45/cache/limo_episode --adapter P=$P --adapter S=$S --adapter PS=$PS --bag $BAG > $D45_EXP/runs/eval_main.log 2>&1
PYTHONUNBUFFERED=1 timeout 600 $PY multipath.py $D45_EXP/runs/multipath_1.json $BAG --cache limo_single=$D45/cache/limo_single --cache limo_episode=$D45/cache/limo_episode --adapter P=$P --adapter PS=$PS --n 16 > $D45_EXP/runs/multipath_1.log 2>&1
PYTHONUNBUFFERED=1 timeout 300 $PY full_reload.py $P $D45_EXP/runs/eval_main.jsonl P $D45/cache/limo_single $D45_EXP/runs/full_reload_P.json > $D45_EXP/runs/full_reload_P.log 2>&1
