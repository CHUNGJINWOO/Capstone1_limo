#!/usr/bin/env bash
# 재시작 진단 격리망 실행 1회(기존 run_vnet.sh 무수정, 보안 정적 피어). 사용: analysis/diag_vrun.sh <run_id> <i1d_idle|i1d_active|i1d_cancel>
# 종료 0 = 점검 전부 PASS·잔류 0·원자료 보존 성공. 0이 아니면 다음 실행을 하지 않는다. 0이어도 I-1 통과가 아니다.
cd "$(dirname "$0")/.." || exit 2
id="${1:?run_id}"; sc="${2:?scenario}"
case "$sc" in i1d_idle|i1d_active|i1d_cancel) ;; *) echo "알 수 없는 시나리오: $sc" >&2; exit 2;; esac
[ ! -e "runs/$id" ] && [ ! -e "runs/$id.console.log" ] || { echo "run_id가 이미 있음: $id" >&2; exit 3; }
sha256sum -c --quiet baseline/diag_inputs.sha256 || { echo "입력 해시 불일치: 중단" >&2; exit 4; }
# 안쪽 한도(540 s)를 바깥(590 s)보다 짧게: 시간 초과 때도 보호기가 먼저 끝내고 원자료 보존 단계가 돈다.
env D5_SEC=1 D5_LINK=static D5_RUN_LIMIT_S=540 timeout 590 tests/vnet/run_vnet.sh "$id" "$sc" none d5 > "runs/$id.console.log" 2>&1; rc=$?
python3 -I -B analysis/i1_report.py "runs/$id" "$rc"; verdict=$?
[ -f "runs/$id/diag_notes.json" ] && cat "runs/$id/diag_notes.json"
if [ -d "runs/$id" ]; then python3 -I -B analysis/diag_timeline.py "runs/$id" | tee "runs/$id/diag_timeline.txt"; fi
exit $verdict
