#!/usr/bin/env bash
# guarded_run의 정리 보장 시험: 정상 종료·명령 실패·시간 초과·SIGINT·SIGTERM·실행기 SIGKILL 각각 뒤에, setsid로 벗어난 손자까지
# 남지 않는지 /proc의 표식 환경변수로 확인한다. 사용: test_guarded.sh <새 출력 폴더>
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"; OUT="$1"; [ ! -e "$OUT" ] || exit 3; mkdir -p "$OUT"
left() { local n=0 e; for e in /proc/[0-9]*/environ; do { tr '\0' '\n' < "$e"; } 2>/dev/null | grep -qx "D5_GUARDTEST=$1" && n=$((n+1)); done; echo $n; }
PAYLOAD='setsid bash -c "sleep 60 & sleep 60" >/dev/null 2>&1 & (python3 -I -c "while True: pass" >/dev/null 2>&1 &); sleep 0.5'
one() { local name="$1" limit="$2" body="$3" sig="${4:-}"; mkdir -p "$OUT/$name"
  D5_GUARDTEST="$name" bash -c "source '$HERE/guarded.sh'; guarded_run '$OUT/$name' $limit -rn bash -c '$body'" > "$OUT/$name/log" 2>&1 &
  local r=$!
  if [ -n "$sig" ]; then sleep 1.5; local during; during=$(left "$name"); kill -$sig $r; fi
  wait $r; local rc=$?; sleep 3.0; local n; n=$(left "$name")   # 외부 정리 없이 스스로 사라져야 한다
  echo "$name rc=$rc during=${during:--} leftover=$n $([ "$n" = 0 ] && echo PASS || echo FAIL)" | tee -a "$OUT/result.txt"; }
one normal 30 "$(printf %s "$PAYLOAD" | sed "s/'/'\\\\''/g")"
one error 30 "$PAYLOAD; exit 7"
one timeout 3 "$PAYLOAD; sleep 60"
one sigint 30 "$PAYLOAD; sleep 60" INT
one sigterm 30 "$PAYLOAD; sleep 60" TERM
one runner_kill 30 "$PAYLOAD; sleep 60" KILL
echo "--- 전체 표식 잔류: $(for t in normal error timeout sigint sigterm runner_kill; do left $t; done | paste -sd+ | bc)" | tee -a "$OUT/result.txt"
