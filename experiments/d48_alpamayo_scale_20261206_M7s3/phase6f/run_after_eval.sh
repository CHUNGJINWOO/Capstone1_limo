#!/usr/bin/env bash
# [d48] d47 adapter 평가(pid 인자)가 끝난 뒤: 평가 요약 -> GPU(BF16) 동치성 시험 -> CPU(FP32) 기준 시험을 차례로 실행한다.
# GPU 와 RAM 을 한 번에 한 작업만 쓰게 하려는 직렬화이다. 각 시험은 d45 guard(RAM·온도·디스크·swap)를 그대로 쓴다.
# 사용: bash run_after_eval.sh <평가 pid>
cd "$(dirname "$0")/../../.." || exit 1
ROOT=$PWD
P=$ROOT/experiments/d48_alpamayo_scale_20261206_M7s3/phase6f
B=$ROOT/local_data/d48_alpamayo_scale_M7s3/phase6f
E=$ROOT/experiments/d47_path_eval_20261206_E5q2

for _ in $(seq 1 360); do kill -0 "$1" 2>/dev/null || break; sleep 15; done
if kill -0 "$1" 2>/dev/null; then echo "평가가 90분 안에 끝나지 않아 중단"; exit 2; fi
tail -1 "$E/runs/adapter_eval.jsonl" | head -c 200; echo
(cd "$E" && /usr/bin/python3 -s -B analyze_adapters.py runs/adapter_eval.jsonl runs/summary_adapters.json > runs/analyze_adapters.log 2>&1)
echo "analyze_adapters rc=$?"

other=$(nvidia-smi --query-compute-apps=used_memory --format=csv,noheader,nounits | awk '{s+=$1} END {print s+0}')
echo "GPU compute 사용 중 MiB: $other"
source "$ROOT/experiments/d45_alpamayo_train_20261205_T3k1/scripts/env.sh"
if [ "$other" -lt 1500 ]; then
  timeout 3000 "$D45/venv/bin/python" -s -B "$P/parity7a.py" gpu "$B/gpu_bf16" > "$P/runs/gpu_bf16.log" 2>&1
  echo "gpu parity rc=$?"
else
  echo "다른 GPU 작업이 있어 GPU 시험 SKIP"
fi
CUDA_VISIBLE_DEVICES= timeout 3600 "$D45/venv/bin/python" -s -B "$P/parity7a.py" cpu "$B/cpu_fp32_r2" > "$P/runs/cpu_fp32_r2.log" 2>&1
echo "cpu parity rc=$?"
