#!/usr/bin/env bash
# 비교 실행 묶음. 기동 실패(NOT_READY·NO_GROUND_TRUTH)만 새 이름으로 최대 2회 다시 한다. 실패 실행도 지우지 않는다.
# 사용: queue.sh <묶음 이름>
HERE="$(cd "$(dirname "$0")" && pwd)"; E="$HERE/.."; Q="${1:?batch}"; LOG="$E/runs/$Q.queue.log"
run() { # variant map deadband seconds rep
  for t in a b c; do
    n="${Q}_$2_db$3_$1_$5$t"
    "$HERE/run_cmp.sh" "$n" "$1" "$2" "$3" "$4" > "$E/runs/$n.console" 2>&1; rc=$?
    err=$(python3 -c "import json;print(json.load(open('$E/runs/$n/result.json')).get('error',''))" 2>/dev/null || echo NO_RESULT)
    echo "$(date +%T) $n rc=$rc error=$err" >> "$LOG"
    case "$err" in NOT_READY*|NO_GROUND_TRUTH|NO_RESULT) continue ;; *) break ;; esac
  done
}
for rep in 1 2; do
  for v in base A B; do run $v floor 0.2 360 $rep; done
  for v in base A B; do run $v room 0.2 240 $rep; done
done
for v in base A B; do run $v floor 0.0 360 1; done
echo "$(date +%T) QUEUE_DONE" >> "$LOG"
