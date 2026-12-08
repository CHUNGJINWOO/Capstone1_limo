#!/usr/bin/env bash
# 4C 런타임 시험 묶음 실행기. **별도 승인 전에는 실행하지 않는다.**
# 사용: s4c_run.sh <smoke|boundary|prebeat|fault|frames|delay|revoke|restart> <새 접두사> <다른 담당자의 자원 반환 기록 파일>
# 후보 해시는 baseline/candidate.sha256. 시작 전에 preflight.py가 경로·산출물·해시·잠금·잔류 프로세스를 확인한다.
# 한 번에 한 실행. 재시도하지 않는다. 실패 기록은 지우거나 다시 돌리지 않는다.
# 원자료: 보존·검증 공통 규칙(evidence_rules)을 통과한 실행의 임시 폴더만 보존 도구가 지운다. 통과하지 못하면 남는다.
# 모든 실행: SROS2 Enforce + 정적 피어(analysis/vrun.sh), 시계 감시, 계측(D5_CLOCK_TRACE=1), 모의 바퀴. 공지 주기는 기본값.
cd "$(dirname "$0")/.." || exit 2
STAGE="${1:?stage}"; P="${2:?새 접두사}"; RETURN="${3:?자원 반환 기록 파일}"
EXP="$PWD"; REAL="$EXP/build_ingest/install/clock_ingest/lib/clock_ingest/clock_ingest_node"; RELAY="$EXP/tests/vnet/clock_frame_relay.py"
BASE=baseline/candidate.sha256
abort() { echo "S4C_ABORTED run=$1 reason=$2 code=$3 $(date -Is)"; exit "$3"; }
case "$STAGE" in smoke|boundary|prebeat|fault|frames|delay|revoke|restart) ;; *) abort "-" "unknown stage $STAGE" 2 ;; esac
[ -s "$RETURN" ] || abort "-" "resource return record not found: $RETURN" 30
python3 -I -B tests/vnet/preflight.py "$EXP" || abort "-" "preflight failed" 31
mkdir -p runs
one() {  # <run 이름> <시나리오> <판정 종류> [환경...]
  local id="$P-$1" scen="$2" kind="$3" w; shift 3
  [ -e "runs/$id" ] && abort "$id" "run ID already exists" 26
  [ -e "runs/$id.libwatch.json" ] && abort "$id" "run ID already exists" 26
  flock -n "/tmp/d5-testbench-$(id -u).lock" true || abort "$id" "bench lock busy" 27
  # 적재 라이브러리 관측(읽기 전용). 실행과 함께 돌고 실행이 끝나면 멈춘다.
  timeout 600 python3 -I -B analysis/libwatch.py "$id" "runs/$id.libwatch.json" "runs/$id.libwatch.stop" > "runs/$id.libwatch.log" 2>&1 & w=$!
  analysis/vrun.sh "$id" "$scen" none D5_CLOCK_TRACE=1 "$@"
  touch "runs/$id.libwatch.stop"; wait "$w"
  grep -q '시작하지 않음' "runs/$id.console.log" 2>/dev/null && abort "$id" "bench lock busy" 27
  python3 -I -B analysis/s4c_gate.py "runs/$id" "$BASE" "$kind" || abort "$id" "gate" "$?"
}
case "$STAGE" in
  smoke)     one normal func normal
             one fdaudit clk_fdaudit check
             one ikill clk_ikill fault ;;
  boundary)  one acl clk_acl check
             one ingest_as_central failclosed closed_denied D5_SEC_BREAK=ingest_as_central
             one ingest_missing failclosed closed_missing D5_SEC_BREAK=ingest_missing
             one rogue clk_rogue discovery
             one second_bias clk_second discovery D5_SECOND_BIAS_NS=5000000 ;;
  prebeat)   one prebeat clk_prebeat prebeat "D5_CLOCK_INGEST=$RELAY" "D5_REAL_INGEST=$REAL" D5_RELAY_HOLD=1 ;;
  fault)     one ieof clk_ieof fault
             one istop clk_istop fault ;;
  frames)    for k in magic version oversize graph9 seq_gap seq_repeat instance stale dropped type4 partial_eof; do
               one "f_$k" "clk_f_$k" fault "D5_CLOCK_INGEST=$RELAY" "D5_REAL_INGEST=$REAL"
             done ;;
  delay)     one ipcdelay100 clk_ipcdelay100 normal "D5_CLOCK_INGEST=$RELAY" "D5_REAL_INGEST=$REAL"
             one ipcdelay1200 clk_ipcdelay1200 fault "D5_CLOCK_INGEST=$RELAY" "D5_REAL_INGEST=$REAL" ;;
  revoke)    one ikill_logdelay clk_ikill fault D5_TEST_EVENT_DELAY_MS=1000
             one ikill_norevoke clk_ikill fault D5_TEST_DROP_REVOKE=revoke
             one ikill_noedge clk_ikill fault D5_TEST_DROP_REVOKE=all ;;
  restart)   one recover recover restart D5_RECOVER_FAULT=ingest_kill D5_RECOVER_AUDIT=1 ;;
esac
echo "S4C_STAGE_DONE $STAGE $(date -Is)"
