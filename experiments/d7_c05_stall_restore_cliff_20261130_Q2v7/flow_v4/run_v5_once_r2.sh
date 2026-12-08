#!/usr/bin/env bash
# [Claude-05 2026-11-30] V5 Gazebo 1회 실행 보조 r2(fix8_s3lease 반영 뒤용, 시뮬 전용, 제품·시험 코드 아님). 사용: run_v5_once.sh <loc|s3> <새 run_id>
#   loc: 저장 지도(V4 m3) 위치추정만(D5_STAGE=loc D5_LOC_ONLY=1). 주행 승인·정상 목표 없음. 속도 출력이 나오면 즉시 중단.
#   s3 : Fleet 웹 API 맵핑(D5_WEBMAP=1, P1, o6). 정지 점검이 FAIL이면 즉시 중단. 링크 끊김은 central_net SIGSTOP 모사.
# 하는 일: 입력 해시(V5 baseline 값) 확인 → 공용 잠금(바깥 flock) → 상한 15분 → 실패 시 SIGINT 중단. 판정은 하지 않는다.
set -u
MODE="${1:?loc|s3}"; ID="${2:?run_id}"
HERE="$(cd "$(dirname "$0")" && pwd)"; REPO="$(cd "$HERE/../../.." && pwd)"
V5="$REPO/experiments/d10_integ_v5_20261130_P4m1"; M3="$REPO/experiments/d9_integ_v4_20261130_J3r8/runs/m3_o6_p1_20261130"
OUT="$V5/runs/$ID"; LOG="$HERE/console/$ID"
case "$MODE" in
  loc) ENVS=(D5_STAGE=loc D5_LOC_ONLY=1 "D5_MAP_FROM=$M3")
       STOP_FAIL='^\[FAIL\] (never_armed|no_motion_in_localization_only) ' ;;
  s3)  ENVS=(D5_STAGE=full D5_WEBMAP=1 D5_NAV_PROFILE=o6 "D5_FRONTIER_EXE=$REPO/experiments/d5_p1_gz_20261129_J2w6/p1/bin/explore"
             D5_FRONTIER_SHA=b5701c1c46912317ce2d8862323ace122bf8276e119fcd5f74da24cc4491bb07)
       STOP_FAIL='^\[FAIL\] (motion_not_allowed_before_arm|arm_alone_causes_no_motion|no_motion_while_paused|no_motion_after_stop|web_cancel_confirmed_and_stops|link_cut_stops_output|no_auto_restart_after_link_restore|no_motion_after_disarm) ' ;;
  *) echo "loc|s3" >&2; exit 2 ;;
esac
[ ! -e "$OUT" ] && [ ! -e "$LOG" ] || { echo "이미 있는 run_id: $ID" >&2; exit 3; }
cd "$V5"
for pair in 5445b5e2fe85e298:tests/gazebo/run_gazebo.sh 8c8d44302377e014:tests/gazebo/driver_gz.py \
            b4d65634f6319c39:tests/gazebo/edge_gazebo_v4.launch.py c526c5a54862b3b2:tests/gazebo/central_overlay.bash \
            cf1d61c1fc1a2762:candidate/gate/goal_gate_core.py; do
  [ "$(sha256sum "${pair#*:}" | cut -c1-16)" = "${pair%%:*}" ] || { echo "해시 불일치: ${pair#*:}" >&2; exit 4; }
done
if [ "$MODE" = loc ]; then
  [ "$(sha256sum "$M3/maps/d5_final_map.pgm" | cut -c1-16)" = 7d1a3c214cf6d68c ] || { echo "m3 지도 해시 불일치" >&2; exit 4; }
fi
mkdir -p "$LOG"
{ date -Is; echo "mode=$MODE"; printf '%s\n' "${ENVS[@]}"; cat /proc/loadavg; echo "host_shm_fastrtps_before=$(ls /dev/shm | grep -c fastrtps)"
  echo "leftover_before=$(ps -eo cmd | grep -cE '[i]gn gazebo|[r]os2 launch|[a]sync_slam')"; echo "ps_positive_control=$(ps -eo cmd | grep -c '[b]ash')"; } > "$LOG/pre.txt"
setsid env -u D5_CHECKPOINT -u D5_SKIP_NAV -u ODOM_ACTIVE_TOPIC flock -n -o -E 75 "/tmp/d5-testbench-$(id -u).lock" \
  timeout -s INT -k 30 900 env "${ENVS[@]}" bash tests/gazebo/run_gazebo.sh "$ID" > "$LOG/console.log" 2>&1 &
P=$!
while kill -0 "$P" 2>/dev/null; do
  line="$(grep -m1 -E "$STOP_FAIL" "$OUT/driver.log" 2>/dev/null)"
  if [ -z "$line" ] && [ "$MODE" = loc ]; then      # 위치추정만: Safety Gate 출력이 0이 아닌 값이 한 번이라도 나오면 중단
    line="$(awk -F, '($2 > 0.001 || $2 < -0.001 || $3 > 0.001 || $3 < -0.001) { print "nonzero locked cmd " $0; exit }' "$OUT/locked.csv" 2>/dev/null)"
  fi
  if [ -n "$line" ]; then
    T="$(pgrep -P "$P" | head -1)"
    echo "ABORT $(date -Is) timeout_pid=$T :: $line" | tee "$LOG/abort.txt"
    [ -n "$T" ] && kill -INT "$T"
    break
  fi
  sleep 0.5
done
wait "$P"; RC=$?
{ date -Is; echo "rc=$RC"; echo "host_shm_fastrtps_after=$(ls /dev/shm | grep -c fastrtps)"
  echo "leftover_after=$(ps -eo cmd | grep -cE '[i]gn gazebo|[r]os2 launch|[a]sync_slam')"
  echo "ps_positive_control=$(ps -eo cmd | grep -c '[b]ash')"; } > "$LOG/post.txt"
cat "$LOG/pre.txt" "$LOG/post.txt"; tail -3 "$OUT/runner.log" 2>/dev/null
[ -f "$LOG/abort.txt" ] && cat "$LOG/abort.txt"
echo "V5_RUN_DONE $MODE $ID rc=$RC"
