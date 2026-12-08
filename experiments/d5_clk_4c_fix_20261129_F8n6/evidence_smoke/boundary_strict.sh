#!/usr/bin/env bash
# s4c_run.sh의 boundary 단계와 **같은 명령**(사전 검사, 관측기, vrun, 게이트)을 같은 순서로 실행하고, 실행마다 strict_check.py를 더한다.
# 승인된 도구 파일은 고치지 않는다. 사용: boundary_strict.sh <접두사> <다른 담당자의 자원 반환 기록 파일>
cd "$(dirname "$0")/.." || exit 2
P="${1:?새 접두사}"; RETURN="${2:?자원 반환 기록 파일}"; EXP="$PWD"; BASE=baseline/candidate.sha256
abort() { echo "S4C_ABORTED run=$1 reason=$2 code=$3 $(date -Is)"; exit "$3"; }
[ -s "$RETURN" ] || abort "-" "resource return record not found: $RETURN" 30
python3 -I -B tests/vnet/preflight.py "$EXP" || abort "-" "preflight failed" 31
mkdir -p runs
one() {  # <run 이름> <시나리오> <판정 종류> [환경...]
  local id="$P-$1" scen="$2" kind="$3" w; shift 3
  [ -e "runs/$id" ] && abort "$id" "run ID already exists" 26
  [ -e "runs/$id.libwatch.json" ] && abort "$id" "run ID already exists" 26
  flock -n "/tmp/d5-testbench-$(id -u).lock" true || abort "$id" "bench lock busy" 27
  timeout 600 python3 -I -B analysis/libwatch.py "$id" "runs/$id.libwatch.json" "runs/$id.libwatch.stop" > "runs/$id.libwatch.log" 2>&1 & w=$!
  analysis/vrun.sh "$id" "$scen" none D5_CLOCK_TRACE=1 "$@"
  touch "runs/$id.libwatch.stop"; wait "$w"
  grep -q '시작하지 않음' "runs/$id.console.log" 2>/dev/null && abort "$id" "bench lock busy" 27
  python3 -I -B analysis/s4c_gate.py "runs/$id" "$BASE" "$kind" || abort "$id" "gate" "$?"
  python3 -I -B evidence_smoke/strict_check.py run "runs/$id" "$kind" || abort "$id" "strict" "$?"
}
one acl clk_acl check
one ingest_as_central failclosed closed_denied D5_SEC_BREAK=ingest_as_central
one ingest_missing failclosed closed_missing D5_SEC_BREAK=ingest_missing
one rogue clk_rogue discovery
one second_bias clk_second discovery D5_SECOND_BIAS_NS=5000000
# 여기까지 왔으면 5회는 모두 게이트·엄격 판정을 통과했다. 필수 계약(결속 검사 증명)은 따로 판정해 종료값으로 남긴다.
rc=0; python3 -I -B evidence_smoke/strict_check.py stage "runs/$P-rogue" "runs/$P-second_bias" || rc=$?
echo "S4C_STAGE_DONE boundary runs=5 contract_exit=$rc $(date -Is)"
exit "$rc"
