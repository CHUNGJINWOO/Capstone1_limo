#!/usr/bin/env bash
# [Claude-05 2026-11-30] 복구 정상 경로 1회(시뮬 전용). 사용: run_restore_once.sh <새 run_id>
# 공용 잠금 안에서 run_restore_flow.sh를 상한 12분으로 실행. 정지 확인 점검이 FAIL이면 SIGINT 중단. 판정은 result_*.json으로.
set -u
ID="${1:?run_id}"; HERE="$(cd "$(dirname "$0")" && pwd)"; REPO="$(cd "$HERE/../../../.." && pwd)"
OUT="$REPO/experiments/d11_integ_v6_20261130_K2r7/runs/$ID"; LOG="$HERE/console/$ID"
[ ! -e "$OUT" ] && [ ! -e "$LOG" ] || { echo "이미 있는 run_id: $ID" >&2; exit 3; }
mkdir -p "$LOG"
{ date -Is; cat /proc/loadavg; sha256sum "$HERE"/run_restore_flow_field.sh "$HERE"/restore_driver_field.py "$HERE"/../restore_field/b/candidate/central/map_field_restore.py "$HERE"/local_side.sh
  echo "leftover_before=$(ps -eo cmd | grep -cE '[i]gn gazebo|[r]os2 launch|[a]sync_slam')"; echo "ps_positive_control=$(ps -eo cmd | grep -c '[b]ash')"; } > "$LOG/pre.txt"
setsid env -u D5_CHECKPOINT -u D5_LOC_ONLY -u D5_MAP_FROM -u D5_WEBMAP -u D5_AMCL_PARAMS -u ODOM_ACTIVE_TOPIC \
  flock -n -o -E 75 "/tmp/d5-testbench-$(id -u).lock" timeout -s INT -k 30 720 env D5_EXPLORE_S="${D5_EXPLORE_S:-60}" D5_NAV_PROFILE=o6 D5_RPP_COLLISION=true \
    D5_FRONTIER_EXE="$REPO/experiments/d5_p1_gz_20261129_J2w6/p1/bin/explore" \
    D5_FRONTIER_SHA=b5701c1c46912317ce2d8862323ace122bf8276e119fcd5f74da24cc4491bb07 \
    bash "$HERE/run_restore_flow_field.sh" "$ID" > "$LOG/console.log" 2>&1 &
P=$!
STOP_FAIL='^\[FAIL\] (save_paused_and_still|save_no_motion_after_stop|resume_no_motion_before_arm|resume_paused_and_still|resume_no_motion_after_stop) '
while kill -0 "$P" 2>/dev/null; do
  if line="$(grep -h -m1 -E "$STOP_FAIL" "$OUT"/driver*.log 2>/dev/null | head -1)" && [ -n "$line" ]; then
    T="$(pgrep -P "$P" | head -1)"; echo "ABORT $(date -Is) :: $line" | tee "$LOG/abort.txt"; [ -n "$T" ] && kill -INT "$T"; break
  fi
  sleep 0.5
done
wait "$P"; RC=$?
{ date -Is; echo "rc=$RC"; echo "leftover_after=$(ps -eo cmd | grep -cE '[i]gn gazebo|[r]os2 launch|[a]sync_slam')"
  echo "ps_positive_control=$(ps -eo cmd | grep -c '[b]ash')"; } > "$LOG/post.txt"
cat "$LOG/pre.txt" "$LOG/post.txt"; grep -hE "^\[(PASS|FAIL)\]" "$OUT"/driver*.log 2>/dev/null | cut -c1-700; tail -3 "$OUT/runner.log" 2>/dev/null
[ -f "$LOG/abort.txt" ] && cat "$LOG/abort.txt"
echo "RESTORE_RUN_DONE $ID rc=$RC"
