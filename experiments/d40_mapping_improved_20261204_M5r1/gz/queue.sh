#!/usr/bin/env bash
# 순서대로 실행. 시작 30 s 안의 안전 래치·기동 실패는 무효로 적고 새 이름으로 최대 2번 더. 무효도 보존. 사용: queue.sh <묶음 이름> "variant map db sec rep" ...
G="$(cd "$(dirname "$0")" && pwd)"; R="$G/../runs"; Q="${1:?batch}"; shift; LOG="$R/$Q.queue.log"
for spec in "$@"; do
  set -- $spec; v=$1 m=$2 db=$3 sec=$4 rep=$5
  for t in a b c; do
    n="${Q}_${m}_db${db}_${v}_${rep}${t}"
    "$G/run.sh" "$n" "$v" "$m" "$db" "$sec" > "$R/$n.console" 2>&1; rc=$?
    s=$(python3 -I - "$R/$n/result.json" <<'PY' 2>/dev/null || echo INVALID:NO_RESULT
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
    echo "$(date +%T) $n rc=$rc $s" >> "$LOG"
    [ "$s" = VALID ] && break
  done
done
echo DONE >> "$LOG"
