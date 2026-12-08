#!/usr/bin/env bash
# 다른 세션의 저부하 시험(00:03–00:43)과 겹친 r1 앞부분 조건(normal·d5·d15·jit)의 재측정. 원래 r1 실행은 그대로 둔다.
# link_matrix.sh와 같은 조건·후보·관측 60 s를 쓴다(코드 변경 없음). 반복 이름 r3.
cd "$(dirname "$0")/.." || exit 2
declare -A CAND=(
  [A]="" [C]="D5_CLOCK_FILTER=interval" [C2]="D5_CLOCK_FILTER=interval2"
  [AD]="D5_CLOCK_QOS=best_effort D5_LINK_DEPTH=1" [CD]="D5_CLOCK_FILTER=interval D5_CLOCK_QOS=best_effort D5_LINK_DEPTH=1"
)
for line in "normal|none|A C C2 AD" "d5|delay 5ms|A C C2 AD" "d15|delay 15ms|A C C2 AD" "jit|delay 12ms 10ms|A C C2 AD CD"; do
  IFS='|' read -r name netem cands <<< "$line"
  for c in $cands; do
    id="m-r3-$name-$c"
    read -ra cenv <<< "${CAND[$c]}"
    [ -e "runs/$id" ] && { echo "SKIP 이미 있음 $id"; continue; }
    for try in 0 1 2 3 4 5; do
      tid="$id"; [ "$try" != 0 ] && tid="$id-t$try"
      analysis/vrun.sh "$tid" linkobs "$netem" D5_LINKOBS_S=60 "${cenv[@]}"
      if grep -q '시작하지 않음' "runs/$tid.console.log" 2>/dev/null; then echo "LOCKED $tid"; sleep 60; continue; fi
      break
    done
  done
done
echo "RERUN_DONE $(date -Is)"
