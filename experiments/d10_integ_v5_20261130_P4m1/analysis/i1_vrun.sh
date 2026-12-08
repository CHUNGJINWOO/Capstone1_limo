#!/usr/bin/env bash
# I-1 격리망 시험 1회(보안 정적 피어 + 시계 감시, 기존 run_vnet.sh 무수정)와 판정. 사용: analysis/i1_vrun.sh <run_id> <시나리오>
# 시나리오: i1_contract i1_stall i1_agent i1_restart fleet. 종료 코드 0일 때만 다음 시험으로 간다.
cd "$(dirname "$0")/.." || exit 2
id="${1:?run_id}"; sc="${2:?scenario}"
[ ! -e "runs/$id" ] && [ ! -e "runs/$id.console.log" ] || { echo "run_id가 이미 있음: $id" >&2; exit 3; }
sha256sum -c --quiet baseline/i1_inputs.sha256 || { echo "입력 해시 불일치: 중단" >&2; exit 4; }
env D5_SEC=1 D5_LINK=static D5_RUN_LIMIT_S=600 timeout 590 tests/vnet/run_vnet.sh "$id" "$sc" none d5 > "runs/$id.console.log" 2>&1; rc=$?
python3 -I -B analysis/i1_report.py "runs/$id" "$rc"
