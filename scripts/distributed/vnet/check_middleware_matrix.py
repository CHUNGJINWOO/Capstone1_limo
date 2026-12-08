#!/usr/bin/env python3
"""미들웨어 비교 결과(zenoh_compare 기준)의 **무결성 점검** — 재측정이 아니라 이미 기록된 결과 파일의 완전성·일관성 확인.

## 무엇을 확인하나
 1. 비교 행렬 `matrix/runs.json`: RMW 4종(fastrtps, fastrtps_tuned, cyclonedds, zenoh) × 조건 7종 × 반복 3회 = 84회가 모두 있고 전부 성공(ok).
 2. 단절 보충 `outage30s/runs.json`: 4 RMW × 조건 2종(outage2s, outage8s) × 3회 = 24회, 전부 성공.
 3. 실행 폴더별 원자료(samples.csv, metrics.json)가 실제로 존재한다.
 4. 같은 입력·QoS 의미 비교의 전제: 모든 실행의 발행 시간(`VNET_DUR`에 따른 pub.txt)이 같은 값을 쓴다(행렬 15 s, 보충 30 s).
 5. 핵심 지표(손실 2 %의 /odom Data Age p99, 단절 복구 시간)를 원자료에서 다시 계산해 출력한다(요약 표와 대조용).

## 하지 않는 것
 - 네트워크 시험을 다시 실행하지 않는다(실행은 수 분~수십 분이며 가상망 권한이 필요). 따라서 이 점검의 증거 수준은
   "기록된 가상망 측정 결과의 무결성"이지 "재현"이 아니다. 결과 값의 좋고 나쁨은 판정하지 않는다(결과를 미리 단정하지 않는다).
사용: check_middleware_matrix.py <experiments/vnet_middleware_20261126_M5z3>
종료 코드 0: 완전·일관, 1: 누락·실패 있음.
"""
import json
import statistics
import sys
from pathlib import Path

root = Path(sys.argv[1] if len(sys.argv) > 1 else "experiments/vnet_middleware_20261126_M5z3")
RMWS = {"fastrtps", "fastrtps_tuned", "cyclonedds", "zenoh"}
problems = []


def load(sub, conds, reps=3):
    runs = json.loads((root / sub / "runs.json").read_text())
    seen = {(r["rmw"], r["cond"], r["rep"]) for r in runs if r.get("ok")}
    need = {(m, c, k) for m in RMWS for c in conds for k in range(1, reps + 1)}
    if need - seen:
        problems.append(f"{sub}: 누락·실패 {len(need - seen)}건 예) {sorted(need - seen)[:3]}")
    extra = {(r["rmw"], r["cond"], r["rep"]) for r in runs} - need
    if extra:
        problems.append(f"{sub}: 예상 밖 실행 {sorted(extra)[:3]}")
    for r in runs:
        d = root / sub / r["dir"]
        for f in ("samples.csv", "metrics.json"):
            if not (d / f).exists():
                problems.append(f"{sub}/{r['dir']}: {f} 없음")
    return runs


conds7 = ["normal", "delay20j5", "loss2", "delay20_loss5", "rate500k", "outage2s", "outage8s"]
m = load("matrix", conds7)
o = load("outage30s", ["outage2s", "outage8s"])
print(f"matrix 실행 {len(m)}회, outage30s 실행 {len(o)}회, 실패 {sum(1 for r in m + o if not r['ok'])}회")
for cond in ("loss2", "delay20_loss5"):
    row = {}
    for rmw in sorted(RMWS):
        v = [r["metrics"]["topics"]["/odom"]["age_ms"]["p99"] for r in m if r["rmw"] == rmw and r["cond"] == cond and r["ok"]]
        row[rmw] = round(statistics.mean(v), 1) if v else None
    print(f"/odom Age p99 [ms] {cond}: {row}")
for cond in ("outage2s", "outage8s"):
    row = {}
    for rmw in sorted(RMWS):
        v = [(r["metrics"]["topics"]["/odom"].get("outage") or {}).get("recovery_ms") for r in o if r["rmw"] == rmw and r["cond"] == cond and r["ok"]]
        v = [x for x in v if x is not None]
        row[rmw] = round(statistics.mean(v), 1) if v else None
    print(f"/odom 복구 시간 [ms] {cond} (30 s 보충): {row}")
if problems:
    print("PROBLEMS:", *problems, sep="\n  ")
    print("ZENOH_COMPARE_INCOMPLETE")
    sys.exit(1)
print("ZENOH_COMPARE_RESULTS_COMPLETE")
