#!/usr/bin/env bash
# [12-01] A~D 비교(각 120 s, 같은 지연 계획: 학교 무부하 재생 + Edge→Central 20 Mbit/s·버스트 손실 1% — 모형 가정). E(interval_drift 그림자)는 모든 run에서 계산.
D=$(cd "$(dirname "$0")" && pwd)
run() { local id="$1"; shift; timeout 250 bash -c 'until flock -n /tmp/d5-testbench-$(id -u).lock true; do read -t 2 <> <(:); done'
  OBS_S=120 timeout 520 bash "$D/run_wifi_replay.sh" "$id" "$D/plan_idle_cap20.txt" D5_UNVERIFIED_TAP=1 D5_CLOCK_SHADOW=interval_drift "$@" > "$D/$id.console.log" 2>&1; echo "$id rc=$? $(date +%T)" >> "$D/abcd_status.txt"; }
run abcd_A_base
run abcd_B5 D5_LINK_HZ=5
run abcd_C5_be D5_LINK_HZ=5 D5_LINK_REL=false D5_LINK_DEPTH=1 D5_LDC_QOS=best_effort
run abcd_D5_fc D5_LINK_HZ=5 D5_LINK_REL=false D5_LINK_DEPTH=1 D5_LDC_QOS=best_effort D5_LINK_FLOW=12000,20
run abcd_B10 D5_LINK_HZ=10
run abcd_B15 D5_LINK_HZ=15
echo DONE >> "$D/abcd_status.txt"
