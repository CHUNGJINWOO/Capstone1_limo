#!/usr/bin/env bash
# S2 통제 실험 실행기. 사용: s2_run.sh <pilot|matrix|focus|probeuse|overhead|steady> <새 접두사> <후보 해시 파일> <자원 반환 기록 파일>
# 한 번에 한 실행. 재시도하지 않는다(잠금이 잡혀 있으면 다른 담당자의 시험이므로 중단). 실패 기록은 지우거나 다시 돌리지 않는다.
# 조건: 공지 주기 3000(대조: 변수 미지정, f4와 같은 프로파일) / 1000 / 500 / 250 ms. 위상 early/mid/late = 참가자가 생기길 바라는
# Central 공지 뒤 시각[ms](달성값은 분석에서 계산). 그 밖의 DDS·SROS2·QoS·안전 설정은 모든 조건에서 같다.
cd "$(dirname "$0")/.." || exit 2
STAGE="${1:?stage}"; P="${2:?새 접두사}"; BASE="${3:?후보 해시 파일}"; RETURN="${4:?다른 담당자의 자원 반환 기록 파일}"
abort() { echo "S2_ABORTED run=$1 reason=$2 code=$3 $(date -Is)"; exit "$3"; }
[ -s "$RETURN" ] || abort "-" "resource return record not found: $RETURN" 30
flock -n "/tmp/d5-testbench-$(id -u).lock" true || abort "-" "bench lock busy" 27
declare -A PHASE=( [3000-early]=100 [3000-mid]=1500 [3000-late]=2900 [1000-early]=100 [1000-mid]=500 [1000-late]=900
                   [500-early]=100 [500-mid]=250 [500-late]=400 [250-early]=50 [250-mid]=125 [250-late]=200 )
one() {  # <run id> <scenario> <gate kind> <trace 0|1> [환경...]
  local id="$1" scen="$2" kind="$3" tr="$4"; shift 4
  [ -e "runs/$id" ] && abort "$id" "run ID already exists" 26
  analysis/vrun.sh "$id" "$scen" none "$@"
  grep -q '시작하지 않음' "runs/$id.console.log" 2>/dev/null && abort "$id" "bench lock busy" 27
  python3 -I -B analysis/s2_gate.py "runs/$id" "$BASE" "$kind" "$tr" || abort "$id" "gate" "$?"
}
second() {  # <period> <phase> <rep> <trace 0|1>
  local envs=("D5_PHASE_MS=${PHASE[$1-$2]}")
  [ "$1" != 3000 ] && envs+=("D5_NET_ANNOUNCE_MS=$1")
  [ "$4" = 1 ] && envs+=("D5_CLOCK_TRACE=1")
  one "$P-p$1-$2-r$3" clk_second second "$4" "${envs[@]}"
}
case "$STAGE" in
  pilot)    for per in 3000 1000 500 250; do second "$per" early 1 1; done ;;
  matrix)   # 블록 설계: 반복마다 조건 순서를 돌려, 시간에 따른 PC 상태 변화가 한 조건에 몰리지 않게 한다.
    PER=(3000 1000 500 250); PH=(early mid late)
    for rep in 1 2 3 4 5; do
      for i in 0 1 2 3; do per="${PER[$(( (i + rep - 1) % 4 ))]}"
        for j in 0 1 2; do second "$per" "${PH[$(( (j + rep - 1) % 3 ))]}" "$rep" 1; done
      done
    done ;;
  focus)    # 250 ms(우선 후보) 3위상×5 + 500 ms(비교 후보) 3위상×3 = 24회. 반복마다 순서를 돌린다.
    PH=(early mid late)
    for rep in 1 2 3 4 5; do
      ORDER=(250); [ "$rep" -le 3 ] && ORDER=(250 500); [ $(( rep % 2 )) = 0 ] && [ "$rep" -le 3 ] && ORDER=(500 250)
      for per in "${ORDER[@]}"; do for j in 0 1 2; do second "$per" "${PH[$(( (j + rep - 1) % 3 ))]}" "$rep" 1; done; done
    done ;;
  probeuse) # 진단: 두 번째 보고기에 +5 ms 편향. 감지 전 응답이 시계 계산에 쓰였는지 본다. early 250·500 각 5회.
    for rep in 1 2 3 4 5; do for per in 250 500; do
      envs=("D5_PHASE_MS=${PHASE[$per-early]}" "D5_NET_ANNOUNCE_MS=$per" "D5_CLOCK_TRACE=1" "D5_SECOND_BIAS_NS=5000000")
      one "$P-p$per-early-r$rep" clk_second second 1 "${envs[@]}"
    done; done ;;
  overhead) for rep in 1 2 3 4 5; do for per in 3000 250; do second "$per" early "$rep" 0; done; done ;;
  steady)   # 장애 없는 주행: CPU·발견 트래픽·Depth 전송 지연·시계 오차 비교
    for rep in 1 2 3; do for per in 3000 250; do
      envs=("D5_CLOCK_TRACE=1"); [ "$per" != 3000 ] && envs+=("D5_NET_ANNOUNCE_MS=$per")
      one "$P-p$per-steady-r$rep" func func 1 "${envs[@]}"
    done; done ;;
  *) abort "-" "unknown stage $STAGE" 2 ;;
esac
echo "S2_STAGE_DONE $STAGE $(date -Is)"
