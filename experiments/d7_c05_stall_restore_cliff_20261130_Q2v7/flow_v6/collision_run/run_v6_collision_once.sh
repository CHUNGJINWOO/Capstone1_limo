#!/usr/bin/env bash
# [Claude-05 2026-11-30] V6 Gazebo '맵핑 → 정지 → 저장' 1회, 제어기 충돌 검사 켬(P1, o6). 시뮬 전용 보조(제품·시험 코드 아님).
# 사용: run_v6_collision_once.sh <새 run_id>   전제: V6에 fix12_rpp_navarg.patch 반영(필수), fix5_record_v6.patch는 선택.
# 하는 일: 입력 해시 확인 → 공용 잠금 안에서 상한 15분 실행 → 정지 확인 점검 FAIL이면 SIGINT 중단 → 충돌 검사가 실제 설정에
#   들어갔는지(d5_nav2_params.yaml) 확인해 적는다. 판정·지표는 잠금 반환 뒤 mapping_run_report.py로 따로.
set -u
ID="${1:?run_id}"; HERE="$(cd "$(dirname "$0")" && pwd)"; REPO="$(cd "$HERE/../../../.." && pwd)"
V6="$REPO/experiments/d11_integ_v6_20261130_K2r7"; OUT="$V6/runs/$ID"; LOG="$HERE/console/$ID"
[ ! -e "$OUT" ] && [ ! -e "$LOG" ] || { echo "이미 있는 run_id: $ID" >&2; exit 3; }
cd "$V6" || exit 3
RG="$(sha256sum tests/gazebo/run_gazebo.sh | cut -c1-16)"; DR="$(sha256sum tests/gazebo/driver_gz.py | cut -c1-16)"
case "$RG:$DR" in
  b99ff99261d2d3b9:3490d7845a5cb943) REC=0 ;;      # fix12만
  f7abe548a3950416:d64f2c160fae5aca) REC=1 ;;      # fix12 + fix5_record_v6 (구독 전용 bag 켬)
  *) echo "해시 불일치: run_gazebo=$RG driver=$DR" >&2; exit 4 ;;
esac
for pair in b4d65634f6319c39:tests/gazebo/edge_gazebo_v4.launch.py c526c5a54862b3b2:tests/gazebo/central_overlay.bash; do
  [ "$(sha256sum "${pair#*:}" | cut -c1-16)" = "${pair%%:*}" ] || { echo "해시 불일치: ${pair#*:}" >&2; exit 4; }
done
grep -q "rpp_collision_check" candidate/launch/d5_central.launch.py || { echo "launch에 rpp_collision_check 없음(integ/32 필요)" >&2; exit 4; }
mkdir -p "$LOG"
{ date -Is; echo "record=$REC"; sha256sum candidate/launch/d5_central.launch.py candidate/gate/goal_gate_core.py tests/gazebo/run_gazebo.sh tests/gazebo/driver_gz.py
  cat /proc/loadavg; echo "host_shm_fastrtps_before=$(ls /dev/shm | grep -c fastrtps)"
  echo "leftover_before=$(ps -eo cmd | grep -cE '[i]gn gazebo|[r]os2 launch|[a]sync_slam')"; echo "ps_positive_control=$(ps -eo cmd | grep -c '[b]ash')"; } > "$LOG/pre.txt"
setsid env -u D5_CHECKPOINT -u D5_LOC_ONLY -u D5_MAP_FROM -u D5_WEBMAP -u D5_AMCL_PARAMS -u ODOM_ACTIVE_TOPIC \
  flock -n -o -E 75 "/tmp/d5-testbench-$(id -u).lock" \
  timeout -s INT -k 30 900 env D5_STAGE=full D5_SKIP_NAV=1 D5_NAV_PROFILE=o6 D5_RPP_COLLISION=true D5_RECORD="$REC" \
    D5_FRONTIER_EXE="$REPO/experiments/d5_p1_gz_20261129_J2w6/p1/bin/explore" \
    D5_FRONTIER_SHA=b5701c1c46912317ce2d8862323ace122bf8276e119fcd5f74da24cc4491bb07 \
    bash tests/gazebo/run_gazebo.sh "$ID" > "$LOG/console.log" 2>&1 &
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
  echo "ps_positive_control=$(ps -eo cmd | grep -c '[b]ash')"
  F="$OUT/map_d5_nav2_params.yaml"      # run_gazebo.sh가 맵핑 단계 설정 사본을 여기에 둔다. 없으면 '확인 못 함'
  echo "nav2_params=$F"; grep -n "use_collision_detection" "$F" 2>/dev/null || echo "use_collision_detection=UNCONFIRMED"; } > "$LOG/post.txt"
cat "$LOG/pre.txt" "$LOG/post.txt"; tail -3 "$OUT/runner.log" 2>/dev/null
[ -f "$LOG/abort.txt" ] && cat "$LOG/abort.txt"
echo "V6_COLLISION_RUN_DONE $ID rc=$RC"
