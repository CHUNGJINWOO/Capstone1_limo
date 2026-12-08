#!/usr/bin/env bash
# [Claude-05] 격리 namespace 안에서 단일 호스트 sim 1회. 바깥(ab_batch.sh)이 namespace·잠금·시간 상한을 맡는다.
# 사용: ab_one_run.sh <단계 A|B|C|D> <새 기록 폴더> <기록 시간 s>
# 왜 이 구조: Claude-03 z1 실행기(gazebo_algo_isolated.sh)와 같은 순서(launch → 8 s → bag → 시간 → bag·launch 종료)를 유지해 비교 가능하게.
set -u
STAGE="${1:?}"; OUT="${2:?}"; DUR="${3:?}"
HERE="$(cd "$(dirname "$0")/.." && pwd)"; REPO="$(cd "$HERE/../../.." && pwd)"
[ "${D5_ISOLATED:-}" = 1 ] || { echo '격리 이름공간에서만' >&2; exit 2; }
[ "$(ip -o link show up | grep -vc ' lo:')" = 0 ] || { echo 'lo 외 인터페이스가 켜져 있음 — 중단' >&2; exit 2; }
[ ! -e "$OUT" ] || { echo "이미 있음: $OUT" >&2; exit 3; }
case "$STAGE" in
  A) P=A_base; PAUSE=false ;;  B) P=B_o6; PAUSE=false ;;  C) P=C_o6_r020; PAUSE=false ;;  D) P=C_o6_r020; PAUSE=true ;;
  *) echo "단계 A|B|C|D" >&2; exit 2 ;;
esac
mkdir -p "$OUT/tmp" "$OUT/ros_log"; R="$OUT/result.txt"; : > "$R"
set +u; source /opt/ros/humble/setup.bash; source "$REPO/capstone_ws/install/setup.bash"; set -u
export ROS_DOMAIN_ID=228 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp IGN_PARTITION="d7c05_$$_$(date +%s)" IGN_IP=127.0.0.1 \
  TMPDIR="$OUT/tmp" ROS_LOG_DIR="$OUT/ros_log" PYTHONDONTWRITEBYTECODE=1
unset ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE ROS_SECURITY_ENABLE
{ echo "stage=$STAGE params=$P pause=$PAUSE dur=$DUR date=$(date -Is)"; cat /proc/loadavg; } > "$OUT/env.txt"
C="$HERE/candidate"
( cd "$C" && sha256sum limo_v1_sim.launch.py explore_safety_pause.py "params/$P.yaml" assets/limo_eval_diff_contact.sdf assets/lounge_contact_world.sdf ) > "$OUT/inputs.sha256"
sha256sum "$HERE/tools/ab_one_run.sh" "$HERE/tools/ab_batch.sh" >> "$OUT/inputs.sha256"
( cd "$REPO/capstone_ws/install" && find limo_capstone limo_depth_obstacles explore_lite -type f \( -name '*.py' -o -name 'explore' -o -name '*.yaml' -o -name '*.sdf' \) ! -path '*/__pycache__/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum ) > "$OUT/installed.sha256"
setsid ros2 launch "$C/limo_v1_sim.launch.py" start_explore:=true nav2_params:="$C/params/$P.yaml" safety_pause:=$PAUSE \
  model:="$C/assets/limo_eval_diff_contact.sdf" world:="$C/assets/lounge_contact_world.sdf" contacts:=true > "$OUT/launch.log" 2>&1 & L=$!
sleep 8
setsid ros2 bag record --include-hidden-topics -o "$OUT/bag" /clock /ground_truth/world_odom /ground_truth/odom /odom_nav2 \
  /odometry/lidar_odom /scan /map /plan /local_costmap/costmap /local_costmap/costmap_updates /local_costmap/published_footprint \
  /global_costmap/costmap /cmd_vel /cmd_vel_raw /stall_detector/status_json /explore/status /explore/frontiers /explore/resume \
  /navigate_to_pose/_action/status /tf /tf_static /limo/contacts > "$OUT/record.log" 2>&1 & B=$!
PD="$OUT/controller_params.yaml"
( sleep 30; timeout 30 ros2 param dump /controller_server > "$PD" 2> "$OUT/param_dump.err" ) & D=$!      # 실제로 읽힌 값 기록
sleep "$DUR"
wait "$D" 2>/dev/null
grep 'process has died' "$OUT/launch.log" | cut -c1-200 > "$OUT/died_before_sigint.txt"
ps -eo pcpu,rss,comm --sort=-pcpu | head -12 > "$OUT/top_at_end.txt"; cat /proc/loadavg >> "$OUT/env.txt"
kill -INT -- -"$B"; for i in $(seq 1 80); do kill -0 "$B" 2>/dev/null || break; sleep 0.25; done; kill -KILL -- -"$B" 2>/dev/null
kill -INT -- -"$L"; for i in $(seq 1 80); do kill -0 "$L" 2>/dev/null || break; sleep 0.25; done
kill -0 "$L" 2>/dev/null && { echo 'INFO FORCED_STOP launch' >> "$R"; kill -KILL -- -"$L"; }
wait "$L" "$B" 2>/dev/null
echo "INFO died_before_sigint=$(wc -l < "$OUT/died_before_sigint.txt")" >> "$R"
echo 'INFO run_finished' >> "$R"
