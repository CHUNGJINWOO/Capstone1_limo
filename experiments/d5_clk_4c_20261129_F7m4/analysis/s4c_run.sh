#!/usr/bin/env bash
# 4C 런타임 시험 묶음 실행기. **별도 승인 전에는 실행하지 않는다.**
# 사용: s4c_run.sh <smoke|boundary|fault|frames|restart> <새 접두사> <후보 해시 파일> <다른 담당자의 자원 반환 기록 파일>
# 한 번에 한 실행. 재시도하지 않는다. 잠금이 잡혀 있으면 중단한다. 실패 기록은 지우거나 다시 돌리지 않는다.
# 모든 실행: SROS2 Enforce + 정적 피어(analysis/vrun.sh), 시계 감시, 계측(D5_CLOCK_TRACE=1), 모의 바퀴. 공지 주기는 기본값(바꾸지 않음).
cd "$(dirname "$0")/.." || exit 2
STAGE="${1:?stage}"; P="${2:?새 접두사}"; BASE="${3:?후보 해시 파일}"; RETURN="${4:?자원 반환 기록 파일}"
EXP="$PWD"; REAL="$EXP/build_ingest/install/clock_ingest/lib/clock_ingest/clock_ingest_node"; RELAY="$EXP/tests/vnet/clock_frame_relay.py"
abort() { echo "S4C_ABORTED run=$1 reason=$2 code=$3 $(date -Is)"; exit "$3"; }
[ -s "$RETURN" ] || abort "-" "resource return record not found: $RETURN" 30
[ -x "$REAL" ] || abort "-" "ingest binary missing" 31
sha256sum -c --quiet "$BASE" || abort "-" "candidate hash mismatch before start" 22
sha256sum -c --quiet baseline/ingest_binary.sha256 || abort "-" "ingest binary hash mismatch" 22
flock -n "/tmp/d5-testbench-$(id -u).lock" true || abort "-" "bench lock busy" 27
one() {  # <run 이름> <시나리오> <판정 종류> [환경...]
  local id="$P-$1" scen="$2" kind="$3"; shift 3
  [ -e "runs/$id" ] && abort "$id" "run ID already exists" 26
  analysis/vrun.sh "$id" "$scen" none D5_CLOCK_TRACE=1 "$@"
  grep -q '시작하지 않음' "runs/$id.console.log" 2>/dev/null && abort "$id" "bench lock busy" 27
  python3 -I -B analysis/s4c_gate.py "runs/$id" "$BASE" "$kind" || abort "$id" "gate" "$?"
}
case "$STAGE" in
  smoke)     one normal func normal
             one fdaudit clk_fdaudit check
             one ikill clk_ikill fault ;;
  boundary)  one acl clk_acl check
             one ingest_as_central failclosed closed D5_SEC_BREAK=ingest_as_central
             one ingest_missing failclosed closed D5_SEC_BREAK=ingest_missing
             one rogue clk_rogue discovery
             one second_bias clk_second discovery D5_SECOND_BIAS_NS=5000000 ;;
  fault)     one ieof clk_ieof fault
             one istop clk_istop fault ;;
  frames)    for k in magic version oversize graph9 seq_gap seq_repeat instance stale dropped type4 partial_eof; do
               one "f_$k" "clk_f_$k" fault "D5_CLOCK_INGEST=$RELAY" "D5_REAL_INGEST=$REAL"
             done ;;
  restart)   one recover recover restart D5_RECOVER_FAULT=ingest_kill ;;
  *) abort "-" "unknown stage $STAGE" 2 ;;
esac
echo "S4C_STAGE_DONE $STAGE $(date -Is)"
