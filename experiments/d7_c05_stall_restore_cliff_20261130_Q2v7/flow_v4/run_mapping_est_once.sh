#!/usr/bin/env bash
# [Claude-05 2026-11-30] V4 Gazebo '맵핑 → 정지 → 저장' 1회 실행 보조(추정기 확인 판: PLICP 주, F4 기록, P1 Frontier, flow_v4_estimator 반영 뒤용)(시뮬 전용, 제품·시험 코드 아님). 사용: run_mapping_once.sh <새 run_id>
# 하는 일: (1) 실행기 해시·잠금·잔류 프로세스를 기록 (2) 공용 잠금 안에서 V4 run_gazebo.sh를 상한 15분으로 실행 — 체크포인트 끔,
#   저장 지도 단계 없음 (3) 드라이버가 '정지 확인' 점검에서 FAIL을 내면 실행을 즉시 SIGINT로 중단한다(모의 로봇만 해당).
# 지표·판정은 하지 않는다(mapping_run_report.py를 잠금 반환 뒤 따로).
set -u
ID="${1:?run_id}"; HERE="$(cd "$(dirname "$0")" && pwd)"; REPO="$(cd "$HERE/../../.." && pwd)"
V4="$REPO/experiments/d9_integ_v4_20261130_J3r8"; OUT="$V4/runs/$ID"; LOG="$HERE/console/$ID"
[ ! -e "$OUT" ] && [ ! -e "$LOG" ] || { echo "이미 있는 run_id: $ID" >&2; exit 3; }
cd "$V4"
for pair in 5b613037e6c513fd:tests/gazebo/run_gazebo.sh 751fc9023b967cae:tests/gazebo/driver_gz.py \
            0ef59bf59f24fa1d:tests/gazebo/edge_gazebo_v4.launch.py c526c5a54862b3b2:tests/gazebo/central_overlay.bash \
            bfa7bcbc21855299:tests/gazebo/estimator_preflight.py cf1d61c1fc1a2762:candidate/gate/goal_gate_core.py; do
  [ "$(sha256sum "${pair#*:}" | cut -c1-16)" = "${pair%%:*}" ] || { echo "해시 불일치: ${pair#*:}" >&2; exit 4; }
done
mkdir -p "$LOG"
{ date -Is; cat /proc/loadavg; echo "host_shm_fastrtps_before=$(ls /dev/shm | grep -c fastrtps)"
  echo "leftover_before=$(ps -eo cmd | grep -cE '[i]gn gazebo|[r]os2 launch|[a]sync_slam')"; echo "ps_positive_control=$(ps -eo cmd | grep -c '[b]ash')"; } > "$LOG/pre.txt"
setsid env -u D5_CHECKPOINT -u D5_LOC_ONLY -u D5_MAP_FROM -u ODOM_ACTIVE_TOPIC flock -n -o -E 75 "/tmp/d5-testbench-$(id -u).lock" \
  timeout -s INT -k 30 900 env D5_STAGE=full D5_SKIP_NAV=1 D5_ESTIMATOR=plicp D5_RECORD=1 D5_NAV_PROFILE=o6 D5_FRONTIER_EXE="$REPO/experiments/d5_p1_gz_20261129_J2w6/p1/bin/explore" D5_FRONTIER_SHA=b5701c1c46912317ce2d8862323ace122bf8276e119fcd5f74da24cc4491bb07 bash tests/gazebo/run_gazebo.sh "$ID" > "$LOG/console.log" 2>&1 &
P=$!
STOP_FAIL='^\[FAIL\] (pause_request_then_paused_with_stationary_evidence|no_motion_while_paused|stop_stopped|no_motion_after_stop) '
while kill -0 "$P" 2>/dev/null; do
  if line="$(grep -m1 -E "$STOP_FAIL" "$OUT/driver.log" 2>/dev/null)"; then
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
echo "MAPPING_RUN_DONE $ID rc=$RC"
