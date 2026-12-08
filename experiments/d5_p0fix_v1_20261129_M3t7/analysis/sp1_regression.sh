#!/usr/bin/env bash
# SP1 후보 회귀(전체 체인, 보안 정적 피어, Mock 바퀴, 시계 추정 latest·reliable = A 구성). 한 번에 하나씩.
# 사용: sp1_regression.sh <접두사> <후보 해시 파일>. 장애 시험은 주입 전 비영 출력이 없으면 그 실행 안에서 FAIL(불성립). 실패 실행은 지우지 않고 다시 돌리지 않는다.
# 1) SP1 거부 구성  2) SP1 구동 중 장애  3) 분산 Watchdog 13종  4) 시계·센서 13종+위조  5) 재생·지연·권한·설정 누락·Fleet·기능·재시작
cd "$(dirname "$0")/.." || exit 2
P="${1:?접두사}"; BASE="${2:?후보 해시 파일(후보 최상위 기준)}"
# 중단 조건(analysis/regress_gate.py): 원자료 보존 실패, 누수, 후보 변경, 예상 밖 FAIL·불성립, 결과 없음, 디스크 부족.
# 중단하면 남은 시험을 실행하지 않는다. 다시 돌리지 않으며 이미 만든 기록은 그대로 둔다.
abort() { echo "REGRESSION_ABORTED run=$1 reason=$2 code=$3 $(date -Is)"; exit "$3"; }
go() {  # <이름> <시나리오> [환경...]
  local id="$P-$1" scen="$2"; shift 2
  [ -e "runs/$id" ] && abort "$id" "run ID already exists" 26
  local tid
  for try in 0 1 2 3 4 5 6 7; do
    tid="$id"; [ "$try" != 0 ] && tid="$id-t$try"
    analysis/vrun.sh "$tid" "$scen" none "$@"
    if grep -q '시작하지 않음' "runs/$tid.console.log" 2>/dev/null; then echo "RESOURCE_BUSY $tid"; sleep 60; continue; fi
    break
  done
  grep -q '시작하지 않음' "runs/$tid.console.log" 2>/dev/null && abort "$tid" "bench lock busy after retries" 27
  python3 -I -B analysis/regress_gate.py "runs/$tid" "$BASE" || abort "$tid" "gate" "$?"
}
go ref-gate-nowatch   sp1_refuse D5_SP1_GATE_NOWATCH=1    D5_SP1_EXPECT=EDGE_GATE_NOT_WATCHING_WATCHDOG
go ref-no-gate-query  sp1_refuse D5_SP1_NO_GATE_QUERY=1   D5_SP1_EXPECT=EDGE_GATE_WATCH_UNVERIFIED
go ref-no-wd-evidence sp1_refuse D5_SP1_NO_WD_TOPIC=1     D5_SP1_EXPECT=EDGE_WATCHDOG_STATUS_STALE
go ref-safety-unlatch sp1_refuse D5_SP1_SAFETY_NO_UNLATCH=1 D5_SP1_EXPECT=EDGE_SAFETY_UNSAFE_CONFIG
go ref-edge-real      sp1_refuse D5_EDGE_PROFILE=real_drive D5_SP1_EXPECT=EDGE_PROFILE_MISMATCH
go ref-central-real   sp1_refuse D5_PROFILE=real_drive    D5_SP1_EXPECT=EDGE_PROFILE_MISMATCH
go ref-both-real-synth sp1_refuse D5_PROFILE=real_drive D5_EDGE_PROFILE=real_drive D5_SP1_EXPECT=EDGE_CLOCK_SOURCE_NOT_REAL
go ref-no-drive       sp1_refuse D5_PROFILE=real_no_drive D5_EDGE_PROFILE=real_drive D5_SP1_EXPECT=PROFILE_NO_DRIVE
for f in wdstop wdkill safetyrestart gatenowatch; do go "stop-$f" "sp1_stop_$f"; done
echo "SP1_CORE_DONE $(date -Is)"
for f in wdkill wdstop safetykill sensor netkill centralkill relaykill linkcut gaterestart adapterkill leaseloss serverkill serverhang; do go "wd-$f" "wd_$f"; done
for f in jump centraljump unsync drift refstale echrony cchrony cchronyhang ekill estop monhang second sensordup forged; do go "clk-$f" "clk_$f"; done
go replay replay
go delayed delayed
go authz-out authz D5_ACL_LABELS=unauth,otherca,monitor
go authz-central authz D5_ACL_LABELS=codec,central
for b in central_plain central_missing gate_missing clock_missing; do go "failclosed-$b" failclosed "D5_SEC_BREAK=$b" D5_WD=0; done
go fleet fleet
go func-shm func D5_SHM=1
go recover recover
echo "REGRESSION_DONE $(date -Is)"
