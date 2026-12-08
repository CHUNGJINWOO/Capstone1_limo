#!/usr/bin/env bash
# [Claude-05 2026-11-30] 자동 맵핑 Gazebo 검증 1회(시뮬 전용). 사용: run_once.sh <새 run_id> <cycles|long> [탐색초] [상한초]
# 하는 일: 입력 해시·실행 전 상태 기록 → 공용 잠금(/tmp/d5-testbench-<uid>.lock) 안에서 상한 시간 실행 → 정지 확인 점검이 FAIL이면
#   SIGINT 중단 → 잔류 프로세스·호스트 SHM 확인 기록. 실패한 실행 폴더도 지우지 않는다. 같은 run_id는 거부한다.
# 현장과 같은 조합: nav_profile=o6, frontier=P1(해시 고정), 제어기 costmap 충돌 검사 켬. 안전 프로파일은 gazebo.
set -u
ID="${1:?run_id}"; PLAN="${2:?cycles|long}"; EXPLORE="${3:-300}"; LIMIT="${4:-600}"
case "$PLAN" in cycles|long|obstacle|lowboxes|start|removal) ;; *) echo "plan은 cycles|long|obstacle|lowboxes|start|removal" >&2; exit 2;; esac
HERE="$(cd "$(dirname "$0")" && pwd)"; REPO="$(cd "$HERE/../../.." && pwd)"; OUT="$HERE/runs/$ID"; LOG="$HERE/console/$ID"
# [Claude-05 12-01] 접촉 판정이 옛 식이거나 바뀐 사본에서는 실행하지 않는다.
python3 -I "$HERE/verify_harness.py" "$HERE" || { echo "접촉 판정 도구 확인 실패: 실행하지 않음" >&2; exit 4; }
[ ! -e "$OUT" ] && [ ! -e "$LOG" ] || { echo "이미 있는 run_id: $ID" >&2; exit 3; }
P1="$REPO/experiments/d5_p1_gz_20261129_J2w6/p1/bin/explore"; SHA=b5701c1c46912317ce2d8862323ace122bf8276e119fcd5f74da24cc4491bb07
# [P1 시제품 비교] D5_P1_EXE·D5_P1_SHA를 주면 그 실행 파일(내 폴더의 시제품)로 시험한다. 비우면 기준 P1.
[ -z "${D5_P1_EXE:-}" ] || { P1="$D5_P1_EXE"; SHA="${D5_P1_SHA:?D5_P1_SHA}"; }
# [world_viscol] D5_GZ_WORLD=<시험 월드>. 실행기(run_gazebo.sh)가 이 값을 받지 못하면 조용히 원래 월드로 돌기 때문에 거부한다.
if [ -n "${D5_GZ_WORLD:-}" ]; then
  [ -f "$D5_GZ_WORLD" ] || { echo "D5_GZ_WORLD 파일 없음: $D5_GZ_WORLD" >&2; exit 5; }
  grep -qF 'export GZ_WORLD="$(realpath "$D5_GZ_WORLD")"' "$HERE/tests/gazebo/run_gazebo.sh" \
    || { echo "tests/gazebo/run_gazebo.sh가 D5_GZ_WORLD를 받지 않는다(harness_fix4의 patch를 적용한다)" >&2; exit 5; }
fi
mkdir -p "$LOG"
{ date -Is; echo "gz_world_requested=${D5_GZ_WORLD:-default}"; echo "plan=$PLAN explore_s=$EXPLORE limit_s=$LIMIT obstacle_margin=${D5_OBSTACLE_MARGIN:-default} obstacle_watch_s=${D5_OBSTACLE_WATCH_S:-40} operator_reset_sim=${D5_AUTOMAP_RESET:-0} p1=${D5_P1_EXE:-baseline} retry_s=${D5_FRONTIER_RETRY_S:-} depth=${D5_DEPTH:-0} depth_costmap=${D5_DEPTH_COSTMAP:-1} gz_nvidia=${D5_GZ_NVIDIA:-0} box_h=${D5_BOX_HEIGHT:-0.60} nudge=${D5_NUDGE:-0} scan220=${D5_SCAN_220:-0} odom_trim=${D5_ODOM_TRIM:-default}"; cat /proc/loadavg; free -m
  (cd "$HERE" && sha256sum tests/gazebo/run_gazebo.sh tests/gazebo/automap_driver.py tests/gazebo/edge_gazebo_v4.launch.py \
     candidate/launch/d5_central.launch.py candidate/gate/goal_gate_core.py candidate/central/map_field_restore.py candidate/central/depth_map_tool.py candidate/central/depth_map_core.py candidate/central/depth_layer.py candidate/central/depth_nav_to_pose_bt.xml)
  sha256sum "$P1" "$REPO"/capstone_ws/src/limo_capstone/config/integrated_{explore,slam,nav2_lidar_only_slow}_params.yaml
  echo "host_shm_fastrtps_before=$(ls /dev/shm | grep -c fastrtps)"
  echo "leftover_before=$(ps -eo cmd | grep -cE '[i]gn gazebo|[r]os2 launch|[a]sync_slam')"; echo "ps_positive_control=$(ps -eo cmd | grep -c '[b]ash')"; } > "$LOG/pre.txt"
cd "$HERE" || exit 3
# [진단용] D5_ODOM_TOPIC=/odom 이면 추정 odom 입력을 바퀴 odom(시뮬)으로 바꾼다. 비우면 현장과 같은 LiDAR odom.
ODOMX=(-u ODOM_ACTIVE_TOPIC); [ -z "${D5_ODOM_TOPIC:-}" ] || ODOMX=("ODOM_ACTIVE_TOPIC=$D5_ODOM_TOPIC")
echo "odom_topic=${D5_ODOM_TOPIC:-/odometry/lidar_odom(default)}" >> "$LOG/pre.txt"
setsid env -u D5_CHECKPOINT -u D5_LOC_ONLY -u D5_MAP_FROM -u D5_WEBMAP -u D5_AMCL_PARAMS "${ODOMX[@]}" \
  flock -w 900 -o -E 75 "/tmp/d5-testbench-$(id -u).lock" \
  timeout -s INT -k 30 "$LIMIT" env D5_STAGE=full D5_SKIP_NAV=1 D5_NAV_PROFILE=o6 D5_RPP_COLLISION=true D5_DRIVER=automap_driver.py \
    D5_AUTOMAP_PLAN="$PLAN" D5_EXPLORE_S="$EXPLORE" D5_FRONTIER_EXE="$P1" D5_FRONTIER_SHA="$SHA" \
    bash tests/gazebo/run_gazebo.sh "$ID" > "$LOG/console.log" 2>&1 < /dev/null &
P=$!
STOP_FAIL='^\[FAIL\] (no_motion_before_arm|[a-z0-9_]+_stopped_and_still|final_pause_stationary|no_motion_after_stop) '
while kill -0 "$P" 2>/dev/null; do
  if line="$(grep -h -m1 -E "$STOP_FAIL" "$OUT"/driver*.log 2>/dev/null | head -1)" && [ -n "$line" ]; then
    T="$(pgrep -P "$P" | head -1)"; echo "ABORT $(date -Is) :: $line" | tee "$LOG/abort.txt"; [ -n "$T" ] && kill -INT "$T"; break
  fi
  timeout 1 tail -f /dev/null
done
wait "$P"; RC=$?
{ date -Is; echo "rc=$RC"; echo "leftover_after=$(ps -eo cmd | grep -cE '[i]gn gazebo|[r]os2 launch|[a]sync_slam')"
  echo "ps_positive_control=$(ps -eo cmd | grep -c '[b]ash')"; echo "host_shm_fastrtps_after=$(ls /dev/shm | grep -c fastrtps)"; } > "$LOG/post.txt"
cat "$LOG/post.txt"; tail -3 "$OUT/runner.log" 2>/dev/null
grep -hE "^\[(PASS|FAIL)\]|^D5_AUTOMAP" "$OUT"/driver*.log 2>/dev/null | cut -c1-400
echo "AUTOMAP_RUN_DONE $ID rc=$RC"
