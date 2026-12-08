#!/usr/bin/env bash
# 링크 조건 × 시계 후보 비교(독점 실행, 한 번에 하나). 사용: link_matrix.sh <반복 표시 r1|r2|...> [관측 s]
# 같은 조건 안에서 후보를 이어서 실행해 호스트 부하의 시간 변화가 후보에 치우치지 않게 한다(반복마다 후보 순서를 뒤집는다).
# 잠금(다른 D5 시험 실행 중)이면 60 s 기다렸다가 새 run_id로 다시 한다. 실패한 실행 폴더는 지우지 않는다.
cd "$(dirname "$0")/.." || exit 2
rep="$1"; obs="${2:-60}"
declare -A CAND=(
  [A]=""
  [C]="D5_CLOCK_FILTER=interval"
  [C2]="D5_CLOCK_FILTER=interval2"
  [AD]="D5_CLOCK_QOS=best_effort D5_LINK_DEPTH=1"
  [CD]="D5_CLOCK_FILTER=interval D5_CLOCK_QOS=best_effort D5_LINK_DEPTH=1"
)
BASE="A C C2 AD"
# 이름|netem|후보 목록|추가 환경(세미콜론 계획은 PLAN으로)
COND=(
  "normal|none|$BASE|"
  "d5|delay 5ms|$BASE|"
  "d15|delay 15ms|$BASE|"
  "jit|delay 12ms 10ms|$BASE CD|"
  "asym|none|$BASE|asym"
  "spike|none|$BASE|spike"
  "sustain|none|$BASE|sustain"
  "bw10|rate 10mbit|$BASE CD|D5_LINK_HZ=5"
  "sat4|rate 4mbit|$BASE|"
  "switch|none|$BASE|switch"
  "loss20|loss 20%|$BASE|"
  "reorder|delay 300ms reorder 70%|$BASE|"
  "bw10aqm|none|A AD|D5_LINK_HZ=5 D5_QDISC=aqm:10mbit"
  "sat4aqm|none|A AD|D5_QDISC=aqm:4mbit"
)
for line in "${COND[@]}"; do
  IFS='|' read -r name netem cands extra <<< "$line"
  read -ra order <<< "$cands"
  if [[ "$rep" == *2 || "$rep" == *4 ]]; then rev=(); for c in "${order[@]}"; do rev=("$c" "${rev[@]}"); done; order=("${rev[@]}"); fi
  for c in "${order[@]}"; do
    id="m-$rep-$name-$c"
    env_args=(D5_LINKOBS_S="$obs")
    case "$extra" in
      asym) env_args+=("D5_NETEM_E=delay 30ms" "D5_NETEM_C=delay 1ms");;
      spike) env_args+=("D5_LINKPLAN=20:netem delay 120ms;21:netem delay 0ms;40:netem delay 120ms;41:netem delay 0ms");;
      sustain) env_args+=("D5_LINKPLAN=20:netem delay 40ms");;
      switch) env_args+=("D5_LINKPLAN=20:link_down;21.5:link_up;21.6:netem delay 12ms 10ms");;
      *) read -ra more <<< "$extra"; env_args+=("${more[@]}");;
    esac
    read -ra cenv <<< "${CAND[$c]}"
    [ -e "runs/$id" ] && { echo "SKIP 이미 있음 $id"; continue; }
    for try in 0 1 2 3 4 5; do
      tid="$id"; [ "$try" != 0 ] && tid="$id-t$try"
      analysis/vrun.sh "$tid" linkobs "$netem" "${env_args[@]}" "${cenv[@]}"
      if grep -q '시작하지 않음' "runs/$tid.console.log" 2>/dev/null; then echo "LOCKED $tid"; sleep 60; continue; fi
      break
    done
  done
done
echo "MATRIX_DONE $rep $(date -Is)"
