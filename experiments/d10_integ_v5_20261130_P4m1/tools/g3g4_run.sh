#!/usr/bin/env bash
# G3(I-1·Fleet)·G4(재시작 회귀) 순서 실행기. **별도 실행 승인 전에는 쓰지 않는다.** 통합 사본의 파일은 고치지 않는다.
# 사용: g3g4_run.sh <통합 사본 폴더> <새 접두사> <다른 담당자의 자원 반환 기록 파일> <i1|restart>
#   i1      : i1_contract → i1_stall → i1_agent → i1_restart → fleet          (analysis/i1_vrun.sh)
#   restart : i1r_idle → active → cancel → proof_fail → repeat → repeat_armed → repeat_armed_active   (analysis/reg_vrun.sh)
# recover(f8 복구·4C 고장 주입)는 환경 변수 변형이 있어 여기에 넣지 않는다(통합 담당 계획을 따른다).
# 중단 기준(조건부 '나'안, 사용자 2026-11-29): 점검·안전 증거·원자료 실패, 실행기 비정상 종료, 시험 중·시점 불명의 충돌이나 예외, 자원 미정리는
# 즉시 중단한다. **정상 정지·승인 폐기·필수 증거 확보 뒤의 정리 단계** 충돌·예외만 그 실행을 FAIL로 남기고 다음 시나리오를 진행한다.
# 비정상 종료가 하나라도 있으면 단계는 PASS가 아니다(STAGE_FAIL, 종료 43). 재시도하지 않는다.
# 실행기의 종료 0만 믿지 않는다: 실행마다 g3g4_verify_run.py로 시나리오 기록·점검·원자료를 다시 확인한다(실패 종료 48).
# 정해진 시험이 모두 실행됐을 때만 STAGE_DONE(아니면 49).
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
INTEG="$(cd "${1:?통합 사본 폴더}" && pwd)" || exit 2
P="${2:?새 접두사}"; RETURN="${3:?자원 반환 기록 파일}"; STAGE="${4:?i1|restart}"
case "$STAGE" in
  i1)      RUNNER=analysis/i1_vrun.sh; LIST="i1_contract i1_stall i1_agent i1_restart fleet"; COUNT=5 ;;
  restart) RUNNER=analysis/reg_vrun.sh; LIST="i1r_idle i1r_active i1r_cancel i1r_proof_fail i1r_repeat i1r_repeat_armed i1r_repeat_armed_active"; COUNT=7 ;;
  *) echo "단계는 i1 또는 restart" >&2; exit 2 ;;
esac
[ -s "$RETURN" ] || { echo "자원 반환 기록이 없음: $RETURN" >&2; exit 30; }
RETURN="$(cd "$(dirname "$RETURN")" && pwd)/$(basename "$RETURN")"
cd "$INTEG" || exit 2
OUT="$INTEG/logs/$P-$STAGE"; LOCK="/tmp/d5-testbench-$(id -u).lock"
mkdir "$OUT" || { echo "이미 있는 실행 이름: $P-$STAGE" >&2; exit 26; }
set -C                                   # 이 실행기의 기록은 덮어쓰지 않는다
stop() { echo "ABORTED step=$1 reason=$2 $(date +%T)" | tee -a "$OUT/summary.txt"; exit "$3"; }
cp -n "$RETURN" "$OUT/resource_return.txt"
idle() {   # 실행 사이마다: 공용 잠금이 비어 있고 다른 시험 프로세스가 없어야 한다
  flock -n "$LOCK" true || stop "$1" "bench lock busy" 27
  local busy; busy="$(pgrep -af 'run_gazebo|run_a3|gzserver|ign gazebo|gz sim|run_vnet\.sh' | grep -v shell-snapshots || true)"
  [ -z "$busy" ] || stop "$1" "test processes alive" 28
}
baseline() {
  local f; for f in baseline/candidate.sha256 baseline/analysis.sha256 baseline/ingest_binary.sha256; do
    sha256sum -c --quiet "$f" >> "$OUT/baseline.log" 2>&1 || stop "$1" "hash mismatch $f" 22; done
}
CRASH='dumped core|Segmentation fault|segfault|SIGSEGV|SIGABRT|terminate called|Fatal Python error|tcache_thread_shutdown|unaligned tcache|double free or corruption|free\(\): invalid|malloc\(\): |corrupted size vs\. prev_size|process has died \[pid [0-9]+, exit code -(4|6|7|8|11)'
baseline preflight
echo "START stage=$STAGE $(date -Is)" >> "$OUT/summary.txt"
runs=(); failed=0
SHM0="$(ls /dev/shm 2>/dev/null | grep -c fastrtps)"
for scen in $LIST; do
  id="$P-${scen//_/-}"
  idle "$id"
  mkdir -p runs
  watch="runs/$id.procwatch.json"; watchstop="runs/$id.procwatch.stop"
  [ ! -e "$watch" ] || stop "$id" "run ID already exists" 26
  start="$(date +%s)"
  timeout 900 nice -n 5 python3 -I -B "$HERE/g3g4_proc_watch.py" "$id" "runs/$id" "$watch" "$watchstop" > "$OUT/$id.watch.log" 2>&1 & pw=$!
  "$RUNNER" "$id" "$scen" > "$OUT/$id.log" 2>&1; rc=$?
  sleep 3; : > "$watchstop"; wait "$pw"; end="$(date +%s)"
  echo "$id scen=$scen rc=$rc $(date +%T)" >> "$OUT/summary.txt"
  runs+=("runs/$id")
  crashed="$(grep -rlE --include='*.log' "$CRASH" "runs/$id" "runs/$id.console.log" 2>/dev/null | tr '\n' ' ')"
  [ -z "$crashed" ] || echo "$id CRASH_OBSERVED files=$crashed" >> "$OUT/summary.txt"
  # 충돌 기록과 시점 판정은 중단 여부와 관계없이 먼저 남긴다.
  python3 -I -B "$HERE/g3g4_crash_judge.py" "runs/$id" "$start" "$end" "$watch" >> "$OUT/summary.txt" 2>&1; j=$?
  [ "$rc" = 0 ] || stop "$id" "runner rc=$rc" 40
  python3 -I -B "$HERE/g3g4_verify_run.py" "runs/$id" "$scen" >> "$OUT/summary.txt" 2>&1 || stop "$id" "run evidence incomplete or inconsistent" 48
  python3 -I -B analysis/verify_raw.py "runs/$id" >> "$OUT/verify_raw.each.log" 2>&1 || stop "$id" "raw evidence verification failed" 47
  case "$j" in
    0) [ -z "$crashed" ] || stop "$id" "crash text present but not classified" 46
       echo "RUN_VERDICT $id PASS" >> "$OUT/summary.txt" ;;
    11) failed=$((failed+1)); echo "RUN_VERDICT $id FAIL(cleanup-stage abnormal exit)" >> "$OUT/summary.txt" ;;
    10) stop "$id" "crash during test or not proven cleanup" 46 ;;
    13) stop "$id" "exception during test or unclear, or stop/revocation not shown" 45 ;;
    *) stop "$id" "crash judge evidence missing (code $j)" 44 ;;
  esac
  python3 -I -B "$HERE/g3g4_clean_check.py" "$id" "runs/$id" "$SHM0" >> "$OUT/summary.txt" 2>&1 || stop "$id" "resources not clean before next run" 28
done
idle verify
[ "${#runs[@]}" = "$COUNT" ] || stop verify "required tests missing: ${#runs[@]}/$COUNT" 49
python3 -I -B analysis/verify_raw.py "${runs[@]}" > "$OUT/verify_raw.log" 2>&1 || stop verify "raw evidence verification failed" 47
baseline after
if [ "$failed" != 0 ]; then
  echo "STAGE_FAIL stage=$STAGE runs=${#runs[@]} failed=$failed $(date -Is)" | tee -a "$OUT/summary.txt"; exit 43
fi
echo "STAGE_DONE stage=$STAGE runs=${#runs[@]} $(date -Is)" | tee -a "$OUT/summary.txt"
