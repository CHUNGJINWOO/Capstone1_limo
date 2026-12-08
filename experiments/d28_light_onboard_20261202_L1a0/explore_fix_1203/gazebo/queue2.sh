#!/usr/bin/env bash
# q1의 빈 칸 채우기. q1에서 확인한 '시작 30 s 안의 센서 지연 안전 래치'(로봇이 움직일 수 없어 비교 불가)도 무효로 보고 새 이름으로 다시 한다(최대 4회).
# 30 s 뒤의 래치는 결과의 일부로 남긴다. 무효 실행도 지우지 않는다. 사용: queue2.sh <묶음 이름>
HERE="$(cd "$(dirname "$0")" && pwd)"; E="$HERE/.."; Q="${1:?batch}"; LOG="$E/runs/$Q.queue.log"
run() { # variant map deadband seconds rep
  for t in a b c d; do
    n="${Q}_$2_db$3_$1_$5$t"
    "$HERE/run_cmp.sh" "$n" "$1" "$2" "$3" "$4" > "$E/runs/$n.console" 2>&1; rc=$?
    v=$(python3 - "$E/runs/$n/result.json" <<'PY' 2>/dev/null || echo INVALID:NO_RESULT
import json, sys
r = json.load(open(sys.argv[1]))
if r.get('error'):
    print('INVALID:' + r['error'][:80])
elif any(x.get('at_s', 0) < 30 for x in r.get('latches', [])):
    print('INVALID:STARTUP_LATCH')
else:
    print('VALID')
PY
)
    echo "$(date +%T) $n rc=$rc $v" >> "$LOG"
    case "$v" in VALID) break ;; esac
  done
}
run base floor 0.0 360 1
run A room 0.2 240 1
run B room 0.2 240 1
run base room 0.2 240 1
run base floor 0.2 360 1
run B floor 0.2 360 1
run A room 0.2 240 2
echo "$(date +%T) QUEUE_DONE" >> "$LOG"
