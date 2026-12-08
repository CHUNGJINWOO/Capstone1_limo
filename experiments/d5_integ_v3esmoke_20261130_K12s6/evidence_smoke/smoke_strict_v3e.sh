#!/usr/bin/env bash
# [V3 2026-11-30] W3k9 smoke_strict.sh 사본. 관측·충돌 판정·자원 확인만 S7c1 도구(결함 주입으로 보강한 판정기)로 바꿨다. 순서·게이트·중단 조건은 같다.
# s4c_run.sh의 smoke 단계와 **같은 명령**(사전 검사, 적재 관측, vrun, 게이트)을 같은 순서로 실행하고, 실행마다 충돌·비정상 종료와 잔류
# 자원을 판정한다. 기준선의 도구 파일은 고치지 않는다. 사용: smoke_strict.sh <새 접두사> <자원 반환 기록>
# 사용자 승인(2026-11-29): 정상 정지·승인 폐기·필수 증거 확보 **뒤의 정리 단계 예외**만(판정 11) 그 실행을 FAIL로 남기고 다음 시험을 진행.
#   게이트 실패, 충돌(10), 실행 중·시점 불명 예외나 전제 불충족(13), 근거 부족(12), 다음 실행 전 자원 미정리는 즉시 중단.
# 비정상 종료가 있는 실행은 PASS가 아니며, 단계 PASS는 모든 실행이 PASS일 때뿐이다.
cd "$(dirname "$0")/.." || exit 2
P="${1:?새 접두사}"; RETURN="${2:?자원 반환 기록 파일}"; EXP="$PWD"; BASE=baseline/candidate.sha256
SUM="evidence_smoke/$P.summary.txt"; [ ! -e "$SUM" ] || { echo "summary exists" >&2; exit 26; }
say() { echo "$*" | tee -a "$SUM"; }
abort() { say "SMOKE_ABORTED run=$1 reason=$2 code=$3 $(date -Is)"; say "SMOKE_STAGE=FAIL"; exit "$3"; }
[ -s "$RETURN" ] || abort "-" "resource return record not found" 30
python3 -I -B tests/vnet/preflight.py "$EXP" | tee -a "$SUM"; [ "${PIPESTATUS[0]}" = 0 ] || abort "-" "preflight failed" 31
mkdir -p runs; failed=0
SHM0="$(ls /dev/shm | grep -c fastrtps)"
python3 -I -B tools/g3g4_clean_check.py - - "$SHM0" | tee -a "$SUM"; [ "${PIPESTATUS[0]}" = 0 ] || abort "-" "resources not clean before start" 28
one() {  # <run 이름> <시나리오> <판정 종류> [환경...]
  local id="$P-$1" scen="$2" kind="$3" w pw start end gate j c; shift 3
  [ -e "runs/$id" ] && abort "$id" "run ID already exists" 26
  [ -e "runs/$id.libwatch.json" ] && abort "$id" "run ID already exists" 26
  flock -n "/tmp/d5-testbench-$(id -u).lock" true || abort "$id" "bench lock busy" 27
  start="$(date +%s)"
  timeout 600 python3 -I -B analysis/libwatch.py "$id" "runs/$id.libwatch.json" "runs/$id.libwatch.stop" > "runs/$id.libwatch.log" 2>&1 & w=$!
  timeout 600 nice -n 5 python3 -I -B tools/g3g4_proc_watch.py "$id" "runs/$id" "runs/$id.procwatch.json" "runs/$id.procwatch.stop" > "runs/$id.procwatch.out" 2>&1 & pw=$!
  analysis/vrun.sh "$id" "$scen" none D5_CLOCK_TRACE=1 "$@" | tee -a "$SUM"
  touch "runs/$id.libwatch.stop"; wait "$w"
  sleep 3; touch "runs/$id.procwatch.stop"; wait "$pw"; end="$(date +%s)"
  grep -q '시작하지 않음' "runs/$id.console.log" 2>/dev/null && abort "$id" "bench lock busy" 27
  python3 -I -B analysis/s4c_gate.py "runs/$id" "$BASE" "$kind" 2>&1 | tee -a "$SUM"; gate="${PIPESTATUS[0]}"
  # 게이트가 실패해도 충돌 기록과 잔류 확인은 먼저 남긴다.
  python3 -I -B tools/g3g4_crash_judge.py "runs/$id" "$start" "$end" "runs/$id.procwatch.json" 2>&1 | tee -a "$SUM"; j="${PIPESTATUS[0]}"
  python3 -I -B tools/g3g4_clean_check.py "$id" "runs/$id" "$SHM0" | tee -a "$SUM"; c="${PIPESTATUS[0]}"
  python3 -I -B analysis/edge_timeline_check.py "runs/$id" 2>&1 | tee -a "$SUM"   # [V3e] 독립 Edge 관측 대조(보고 전용, 판정에 쓰지 않음)
  say "RUN_RESULT run=$id gate=$gate abnormal=$j clean=$c window=$start..$end"
  [ "$gate" = 0 ] || { say "RUN_VERDICT $id FAIL(gate)"; abort "$id" "gate" "$gate"; }
  case "$j" in
    0) say "RUN_VERDICT $id PASS" ;;
    11) say "RUN_VERDICT $id FAIL(cleanup-stage exception)"; failed=$((failed+1)) ;;
    10) say "RUN_VERDICT $id FAIL(crash)"; abort "$id" "crash" 40 ;;
    13) say "RUN_VERDICT $id FAIL(exception during test or unclear)"; abort "$id" "exception during test or timing unclear" 41 ;;
    *) say "RUN_VERDICT $id FAIL(evidence)"; abort "$id" "crash judge evidence" 42 ;;
  esac
  [ "$c" = 0 ] || abort "$id" "resources not clean after run" 28
}
one normal func normal
one fdaudit clk_fdaudit check
one ikill clk_ikill fault
say "SMOKE_STAGE_DONE runs=3 failed=$failed $(date -Is)"
if [ "$failed" = 0 ]; then say "SMOKE_STAGE=PASS"; else say "SMOKE_STAGE=FAIL"; exit 43; fi
