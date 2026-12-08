#!/usr/bin/env bash
# Claude-03의 "종료 + 사용 허가" 통지를 받은 뒤에만 실행한다. 공용 잠금으로 감싸 실행한다(저장소 루트에서):
#   flock -n /tmp/d5-testbench-$(id -u).lock bash experiments/d5_web_v2_20261129_N5q3/tools/run_after_permit.sh [all|unit|browser|regress]
# 격리: 빈 network namespace(loopback만), 2코어, nice 19. 실행마다 새 로그 폴더를 만들며 이전 로그를 덮어쓰지 않는다.
# 단계가 실패해도 다음 단계를 계속하고 모두의 종료 코드를 summary.txt에 남긴다. ROS·Gazebo·GPU·공유 포트를 쓰지 않는다.
set -u
PART=${1:-all}
HERE=$(cd "$(dirname "$0")/.." && pwd)
RUN="$HERE/logs/r20_permit_$(date +%Y%m%d_%H%M%S)"
mkdir "$RUN" || exit 2
W=$(mktemp -d "${TMPDIR:-/tmp}/d5v2permit.XXXXXX")
PLAYWRIGHT_DIR=${PLAYWRIGHT_DIR:-$HOME/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright-core}
cp -a "$HERE/candidate" "$W/tree"
find "$W/tree" -name __pycache__ -type d -prune -exec rm -rf {} +
FC="$W/tree/fleet_control"
( cd "$HERE" && find candidate tests -type f ! -path '*/__pycache__/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum ) > "$RUN/inputs.sha256"
{ date; uptime; free -m | head -2; } > "$RUN/load_start.txt"

LOW="nice -n 19 ionice -c3 taskset -c 0-1"
isolated() {   # isolated <제한 시간[s]> <셸 명령>
  HOME="$W" TMPDIR="$W" D5_TREE="$W/tree" PYTHONDONTWRITEBYTECODE=1 PLAYWRIGHT_DIR="$PLAYWRIGHT_DIR" \
    $LOW timeout --kill-after=10 "$1" unshare -rn bash -c "ip link set lo up; cd '$HERE'; $2"
}
note() { echo "$1 rc=$2 $(date +%H:%M:%S)" | tee -a "$RUN/summary.txt"; }

if [ "$PART" = all ] || [ "$PART" = unit ]; then
  isolated 200 "tests/run.sh '$FC' test_d5_v2_mapping_chain test_d5_v2_guide test_d5_v2_map test_d5_v2_cancel test_d5_web_contract test_d5_followup test_d5_proposal_merged probe_recancel > '$RUN/contract.log' 2>&1"
  note contract $?
  isolated 60 "node tests/test_d5_ops_panel.cjs '$FC/server/fleet_server/static' > '$RUN/panel.log' 2>&1"
  note panel $?
fi
if [ "$PART" = all ] || [ "$PART" = browser ]; then
  mkdir -p "$W/e2e_old" "$W/e2e_v2"
  isolated 300 "node tests/e2e_browser.cjs '$FC' '$W/e2e_old' '$RUN/e2e_old' > '$RUN/e2e_old.log' 2>&1"
  note e2e_old $?
  isolated 480 "node tests/e2e_v2_browser.cjs '$FC' '$W/e2e_v2' '$RUN/e2e_v2' > '$RUN/e2e_v2.log' 2>&1"
  note e2e_v2 $?
fi
if [ "$PART" = all ] || [ "$PART" = regress ]; then
  cp -a "$FC" "$W/regress_fc"
  HOME="$W" TMPDIR="$W" $LOW timeout --kill-after=10 560 unshare -rn python3 -s -B "$HERE/tests/regress.py" "$W/regress_fc" "$RUN/regress.json" "$W/regress_work" > "$RUN/regress.log" 2>&1
  note regress $?
fi

{ date; uptime; } > "$RUN/load_end.txt"
# 이 실행의 임시 폴더를 쓰는 프로세스만 확인한다. 남아 있으면 기록하고 이 실행의 것만 종료한다(잠금이 풀리도록).
left=$(pgrep -f -- "$W" || true)
if [ -n "$left" ]; then
  echo "leftover_before_cleanup: $(echo $left)" >> "$RUN/summary.txt"
  kill $left 2>/dev/null; sleep 2; kill -9 $(pgrep -f -- "$W") 2>/dev/null
fi
echo "leftover_after: $(pgrep -fc -- "$W")" >> "$RUN/summary.txt"
echo "work=$W" >> "$RUN/summary.txt"
cat "$RUN/summary.txt"
