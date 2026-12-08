#!/usr/bin/env bash
# [통합 V4] 핵심 단위시험 한 묶음(ROS 노드·DDS·Gazebo 없음). 공용 잠금, nice 19·2코어, 격리 namespace, 전체 5분 이내.
# 판정: 종료 코드 0 + 시험이 1개 이상 실행 + 건너뜀 없음. 하나라도 어기면 전체 FAIL(끝까지 실행해 실패를 모두 보여 준다).
# 사용: integ/run_core_tests.sh <새 실행 이름>
set -u
NAME=${1:?실행 이름}; ROOT=$(cd "$(dirname "$0")/.." && pwd); OUT="$ROOT/integ/logs/$NAME"
NODE_DIR=$(dirname "$(command -v node)")
exec 9>>"/tmp/d5-testbench-$(id -u).lock"
flock -n 9 || { echo "공용 시험 잠금 사용 중: 실행하지 않음" >&2; exit 75; }
mkdir -p "$ROOT/integ/logs" && mkdir "$OUT" || exit 2
(cd "$ROOT" && find candidate tests webtests -type f ! -path '*/__pycache__/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum) > "$OUT/inputs.sha256"
START=$SECONDS; BAD=0
run() {   # run <이름> <py|js> <명령>
  local left=$((285 - SECONDS + START)) log="$OUT/$1.log" rc note=OK
  [ $left -gt 5 ] || { echo "$1 NOT_RUN 시간 상한" | tee -a "$OUT/summary.txt"; BAD=1; return; }
  [ $left -lt 90 ] || left=90
  env -i HOME=/tmp TMPDIR=/tmp PYTHONDONTWRITEBYTECODE=1 PATH="$NODE_DIR:/usr/bin:/bin" LANG=C.UTF-8 \
    nice -n 19 taskset -c 0-1 timeout --kill-after=5 "$left" unshare -rnmpf --mount-proc \
    bash -c "mount -t tmpfs tmpfs /tmp && ip link set lo up && cd '$ROOT' && $3" > "$log" 2>&1 9>&-
  rc=$?
  [ $rc = 0 ] || note="FAIL(rc=$rc)"
  if [ "$2" = py ]; then
    grep -qE '^Ran [1-9][0-9]* test' "$log" || note="FAIL(시험 0개)"
    grep -qE 'skipped=|expected failures=' "$log" && note="FAIL(건너뜀)"
  else [ -s "$log" ] || note="FAIL(빈 출력)"; fi
  [ "$note" = OK ] || BAD=1
  echo "$1 $note $(grep -E '^Ran |^FAILED' "$log" | tr '\n' ' ')" | tee -a "$OUT/summary.txt"
}
run gate_unit py "python3 -s -B tests/test_d5_unit.py"
run safety_sp1 py "python3 -s -B tests/test_sp1.py"
for t in "$ROOT"/integ/tests/test_*.py; do [ -e "$t" ] && run "$(basename "$t" .py)" py "python3 -s -B '$t' '$ROOT'"; done
for m in test_d5_web_contract test_d5_followup test_d5_v2_cancel test_d5_v2_guide test_d5_v2_map test_d5_v2_mapping_chain test_d5_proposal_merged \
         test_d8_s1_map_boundary test_d8_boundaries test_d8_s1_repro test_d8_s3_repro test_d8_s1b_agent_live test_d8_heartbeat test_d8_s1_mission_types test_d8_visitor_cancel test_d5_v3_evidence test_d5_v3_profile test_d8_map_approval test_d8_connected_flow test_d8_rmf_flow test_d12_real_path test_d12_operator test_d16_authority test_d18_visitor_map test_d18_derived_map; do
  run "web_$m" py "D5_TREE='$ROOT/candidate' webtests/run.sh candidate/fleet_control $m"
done
for j in test_d5_ops_panel test_d5_v3_ui test_d5_v3_ui_status test_d8_ui test_d10_reported_pose test_d10_edge_card test_d12_real_path test_d18_ui; do run "js_$j" js "node webtests/$j.cjs candidate/fleet_control/server/fleet_server/static"; done
(cd "$ROOT" && sha256sum -c --quiet "$OUT/inputs.sha256") || { echo "입력이 시험 중 바뀜" | tee -a "$OUT/summary.txt"; BAD=1; }
echo "elapsed=$((SECONDS-START))s RESULT=$([ $BAD = 0 ] && echo PASS || echo FAIL) (단위시험만. 런타임·smoke·실차 아님)" | tee -a "$OUT/summary.txt"
exit $BAD
