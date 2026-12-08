#!/usr/bin/env bash
# [D6 2026-11-30 Claude-03] 격리 Gazebo 알고리즘 시험(SIMULATION). 분산 시스템·보안·Edge Gate 없이 기존 시뮬 launch
#   (limo_integrated_auto_mapping_sim.launch.py: F4 ICP·SLAM·Nav2·explore_lite·기존 Safety Gate)만 돌린다. 실차·호스트 NIC 없음(netns).
#   구동 명령은 이 netns 안의 Gazebo 모델(ros_gz_bridge /cmd_vel)에만 간다. V3e 통합 Gazebo 시험을 대신하지 않는다.
# 판정(미리 정함, '알고리즘이 실제로 돌았는지'만): GT ≥ 500, /odom_nav2 ≥ 500, /map ≥ 2, GT 이동 ≥ 1.0 m, SIGINT 전 프로세스 사망 0(종료 코드 무관).
#   정확도(F4 오차)·지도 성장·STALL 횟수는 판정하지 않고 수치로 기록한다.
# /tmp는 X 소켓(센서 렌더링) 때문에 가리지 않고, TMPDIR·ROS_LOG_DIR은 기록 폴더로, /dev/shm은 사설 tmpfs로 둔다.
# 사용: flock ... unshare -rnmpf --mount-proc bash -c "mount -t tmpfs tmpfs /dev/shm && ip link set lo up && D5_ISOLATED=1 <이 스크립트> <기록 폴더> <초>"
set -u
OUT="${1:?}"; DUR="${2:-180}"; HERE="$(cd "$(dirname "$0")/.." && pwd)"; REPO="$(cd "$HERE/../.." && pwd)"
[ "${D5_ISOLATED:-}" = 1 ] || { echo '격리 이름공간에서만' >&2; exit 2; }
[ "$(ip -o link show up | grep -vc ' lo:')" = 0 ] || { echo 'lo 외 인터페이스가 켜져 있음 — 중단' >&2; exit 2; }
[ ! -e "$OUT" ] || { echo "이미 있음: $OUT" >&2; exit 3; }
mkdir -p "$OUT/tmp" "$OUT/ros_log"; R="$OUT/result.txt"; : > "$R"
set +u; source /opt/ros/humble/setup.bash; source "$REPO/capstone_ws/install/setup.bash"; set -u
export ROS_DOMAIN_ID=226 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp IGN_PARTITION="d6algo_$$" IGN_IP=127.0.0.1 TMPDIR="$OUT/tmp" ROS_LOG_DIR="$OUT/ros_log"
unset ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE ROS_SECURITY_ENABLE
setsid ros2 launch limo_capstone limo_integrated_auto_mapping_sim.launch.py start_explore:=true > "$OUT/launch.log" 2>&1 & L=$!
sleep 8
setsid ros2 bag record -o "$OUT/bag" /ground_truth/odom /odom_nav2 /odometry/lidar_odom /map /cmd_vel /cmd_vel_raw /stall_detector/status_json /clock > "$OUT/record.log" 2>&1 & B=$!
sleep "$DUR"
died_before="$(grep -c 'process has died' "$OUT/launch.log")"; grep 'process has died' "$OUT/launch.log" | cut -c1-200 > "$OUT/died_before_sigint.txt"
ps -eo pcpu,rss,comm --sort=-pcpu | head -12 > "$OUT/top_at_end.txt"
kill -INT -- -"$B"; for i in $(seq 1 60); do kill -0 "$B" 2>/dev/null || break; sleep 0.25; done; kill -KILL -- -"$B" 2>/dev/null
kill -INT -- -"$L"; for i in $(seq 1 80); do kill -0 "$L" 2>/dev/null || break; sleep 0.25; done
kill -0 "$L" 2>/dev/null && { echo 'INFO FORCED_STOP launch' | tee -a "$R"; kill -KILL -- -"$L"; }
wait "$L" "$B" 2>/dev/null
python3 -s -B "$HERE/tests/gazebo_algo_analyze.py" "$OUT/bag" "$OUT/metrics.json" 2> "$OUT/analyze.err" | tee -a "$R"; ar="${PIPESTATUS[0]}"
echo "INFO died_before_sigint=$died_before" | tee -a "$R"
F=0; [ "$ar" = 0 ] || F=1; [ "$died_before" = 0 ] && echo 'PASS no_process_death_before_stop' | tee -a "$R" || { echo 'FAIL process_death_before_stop' | tee -a "$R"; F=1; }
echo "RESULT $([ $F = 0 ] && echo GAZEBO_ALGO_RAN_PASS || echo GAZEBO_ALGO_RAN_FAIL) (정확도 판정 아님)" | tee -a "$R"
exit $F
