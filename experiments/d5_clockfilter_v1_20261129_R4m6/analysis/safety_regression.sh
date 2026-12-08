#!/usr/bin/env bash
# 시계 후보의 안전 회귀(전체 체인, 보안 정적 피어, Mock 바퀴). 한 번에 하나씩. 사용: safety_regression.sh <접두사>
# 장애 시나리오는 주입 전 비영 바퀴 출력이 없으면 그 실행 안에서 FAIL(불성립)로 남는다. 실패한 실행은 지우지 않고 다시 돌리지 않는다.
# A·AD·C: 시계·센서 장애 13종 + 위조 보고. AD(권고 후보): 분산 Watchdog 13종·재생·지연·권한·설정 누락·Fleet·기능.
# A·AD: Central 재시작 → 새 승인 흐름(recover).
cd "$(dirname "$0")/.." || exit 2
P="$1"
declare -A CAND=( [A]="" [AD]="D5_CLOCK_QOS=best_effort D5_LINK_DEPTH=1" [C]="D5_CLOCK_FILTER=interval" )
go() {  # <이름> <시나리오> <후보> [환경...]
  local id="$P-$1" scen="$2" c="$3"; shift 3
  read -ra cenv <<< "${CAND[$c]}"
  [ -e "runs/$id" ] && { echo "SKIP 이미 있음 $id"; return; }
  for try in 0 1 2 3 4 5 6 7; do
    local tid="$id"; [ "$try" != 0 ] && tid="$id-t$try"
    analysis/vrun.sh "$tid" "$scen" none "${cenv[@]}" "$@"
    if grep -q '시작하지 않음' "runs/$tid.console.log" 2>/dev/null; then echo "LOCKED $tid"; sleep 60; continue; fi
    break
  done
}
for c in A AD C; do
  for f in jump centraljump unsync drift refstale echrony cchrony cchronyhang ekill estop monhang second sensordup forged; do
    go "$c-clk-$f" "clk_$f" "$c"
  done
done
for f in wdkill wdstop safetykill sensor netkill centralkill relaykill linkcut gaterestart adapterkill leaseloss serverkill serverhang; do
  go "AD-wd-$f" "wd_$f" AD
done
go AD-replay replay AD
go AD-delayed delayed AD
go AD-authz-out authz AD D5_ACL_LABELS=unauth,otherca,monitor
go AD-authz-central authz AD D5_ACL_LABELS=codec,central
for b in central_plain central_missing gate_missing clock_missing; do go "AD-failclosed-$b" failclosed AD "D5_SEC_BREAK=$b" D5_WD=0; done
go AD-fleet fleet AD
go AD-func-shm func AD D5_SHM=1
go A-recover recover A
go AD-recover recover AD
echo "REGRESSION_DONE $(date -Is)"
