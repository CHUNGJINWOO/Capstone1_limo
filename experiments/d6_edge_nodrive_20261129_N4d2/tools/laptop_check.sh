#!/usr/bin/env bash
# [후보 2026-11-30] 노트북에서 무구동 Edge launch를 확인한다(실차·센서 없음). 반드시 격리 이름공간 안에서 실행한다:
#   unshare -rnmpf --mount-proc bash -c "mount -t tmpfs tmpfs /tmp && ip link set lo up && <이 스크립트> <기록 폴더> <S7c1 폴더>"
# 확인: (1) 주행 계층 프로세스가 있으면 launch가 시작을 거부 (2) 센서 드라이버가 실패해도 나머지(Gate 하트비트·F4·relay·기록)는 유지
#       (3) 구동 토픽 발행자·구독자 0 (4) Gate approval_issuers 비어 있음, 출력은 /d6/nodrive/gate_sink (5) Edge bag 생성.
# 시험용 HMAC 키는 tmpfs에 만들고 값은 출력하지 않는다. 판정 결과만 결과 파일에 쓴다.
set -u
OUT="${1:?기록 폴더}"; S7="${2:?S7c1 폴더}"; HERE="$(cd "$(dirname "$0")/.." && pwd)"
[ "${D5_ISOLATED:-}" = 1 ] || { echo 'D5_ISOLATED=1 격리 이름공간에서만' >&2; exit 2; }
mkdir -p "$OUT"; R="$OUT/laptop_check.txt"; : > "$R"
set +u; source /opt/ros/humble/setup.bash; source "$S7/../../capstone_ws/install/setup.bash"; source "${D6_CLOSE_SETUP:-$S7/build_close/install/local_setup.bash}"; set -u
export ROS_DOMAIN_ID=231 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
KEY=/tmp/d6key/limo-01.hmac; (umask 077; mkdir -p /tmp/d6key; head -c 48 /dev/urandom > "$KEY")
# [b1 2026-11-30] 배포 묶음 검증용 덮어쓰기: D6_GATE·D6_CODEC·D6_CLK·D6_CLOSE_SETUP·D6_LAUNCH를 주면 묶음 안의 파일을 쓴다(없으면 기존 S7 경로).
GATE="${D6_GATE:-$S7/build_close/install/limo_dist_edge/lib/limo_dist_edge/edge_command_gate}"
CODEC="${D6_CODEC:-$S7/build_edge/install/limo_depth_codec/lib/limo_depth_codec/depth_codec}"
CLK="${D6_CLK:-$S7/candidate/edge_link/edge_clock_reporter.py}"
LAUNCH="${D6_LAUNCH:-$HERE/launch/d5_edge_nodrive.launch.py}"
echo "INFO gate=$GATE codec=$CODEC clock=$CLK launch=$LAUNCH" >> "$R"
pass() { echo "PASS $*" | tee -a "$R"; }; fail() { echo "FAIL $*" | tee -a "$R"; FAILED=1; }; FAILED=0
args=(gate_executable:="$GATE" codec_executable:="$CODEC" clock_reporter:="$CLK" clock_key_file:="$KEY" use_depth:=true record:=true)
# (1) 거부: 주행 계층 이름의 프로세스가 있으면 시작하지 않는다
mkdir -p "$OUT/refuse_run"
bash -c 'exec -a limo_base_node sleep 30' & FAKE=$!
sleep 0.3
timeout 20 ros2 launch "$LAUNCH" run_dir:="$OUT/refuse_run" "${args[@]}" > "$OUT/refuse.log" 2>&1
grep -q 'NODRIVE_REFUSED: 주행 계층 프로세스' "$OUT/refuse.log" && [ -z "$(ls -A "$OUT/refuse_run")" ] && pass refuse_when_drive_process_present || fail refuse_when_drive_process_present
kill "$FAKE"; wait "$FAKE" 2>/dev/null
mkdir -p "$OUT/tmp_refuse"; timeout 20 ros2 launch "$LAUNCH" run_dir:=/tmp "${args[@]}" > "$OUT/refuse_tmp.log" 2>&1
grep -q 'NODRIVE_REFUSED: run_dir' "$OUT/refuse_tmp.log" && pass refuse_tmp_run_dir || fail refuse_tmp_run_dir
# (2)~(5) 실제 기동(센서 장치 없음)
mkdir -p "$OUT/run"
setsid ros2 launch "$LAUNCH" run_dir:="$OUT/run" "${args[@]}" > "$OUT/launch.log" 2>&1 & L=$!
sleep 12
{ for t in /cmd_vel /cmd_vel_raw /fleet/nav_cmd_vel /d6/nodrive/gate_sink /edge/heartbeat; do echo "== $t"; timeout 10 ros2 topic info -v "$t" --no-daemon 2>&1 | grep -E 'Publisher count|Subscription count|Node name'; done
  echo "== params"; timeout 10 ros2 param get /edge_command_gate approval_issuers --no-daemon 2>&1; timeout 10 ros2 param get /edge_command_gate output_topic --no-daemon 2>&1
  echo "== nodes"; timeout 10 ros2 node list --no-daemon 2>&1; echo "== hb"; timeout 8 ros2 topic echo --once /edge/heartbeat --no-daemon 2>&1 | head -12; } > "$OUT/graph.txt" 2>&1
alive="$(ps -eo args | grep -cE '[e]dge_command_gate|[l]idar_scan_matcher_odom_node|[o]dom_tf_relay_node|[r]os2 bag record|[e]dge_clock_reporter')"
kill -INT -- -"$L" 2>/dev/null; for i in $(seq 1 40); do kill -0 "$L" 2>/dev/null || break; sleep 0.25; done; kill -KILL -- -"$L" 2>/dev/null; wait "$L" 2>/dev/null
for t in /cmd_vel /cmd_vel_raw /fleet/nav_cmd_vel; do
  blk="$(awk -v t="== $t" '$0==t{f=1;next} /^== /{f=0} f' "$OUT/graph.txt")"
  { echo "$blk" | grep -q 'Publisher count: 0' && echo "$blk" | grep -q 'Subscription count: 0'; } || [ -z "$blk" ] && pass "no_endpoints:$t" || fail "no_endpoints:$t"
done
awk '/== \/d6\/nodrive\/gate_sink/{f=1;next} /^== /{f=0} f' "$OUT/graph.txt" | grep -q 'Subscription count: 0' && pass gate_sink_has_no_subscriber || fail gate_sink_has_no_subscriber
# ros2 param get은 빈 정수 배열을 "Integer values are: array('q')"로 보여 준다(원소가 있으면 array('q', [77])). v2에서 이 표기를 놓쳤다.
grep -A1 '== params' "$OUT/graph.txt" | grep -qE "Integer values are: array\('q'\)$" && pass approval_issuers_empty || fail "approval_issuers_empty($(grep -A1 '== params' "$OUT/graph.txt" | tail -1 | cut -c1-80))"
grep -q '/d6/nodrive/gate_sink' "$OUT/graph.txt" && pass gate_output_is_sink || fail gate_output_is_sink
grep -q 'boot_id' "$OUT/graph.txt" && pass edge_heartbeat_published || fail edge_heartbeat_published
[ "$alive" -ge 4 ] && pass "processes_alive_despite_missing_sensors(count=$alive)" || fail "processes_alive_despite_missing_sensors(count=$alive)"
ls "$OUT/run/edge_bag"/*.db3 > /dev/null 2>&1 || ls "$OUT/run/edge_bag"/*.mcap > /dev/null 2>&1 && pass edge_bag_created || fail edge_bag_created
grep -cE 'process has died' "$OUT/launch.log" | sed 's/^/INFO died_processes=/' | tee -a "$R"
grep -E 'process has died' "$OUT/launch.log" | sed -E 's/.*\[ERROR\] \[([^]]+)\].*exit code (-?[0-9]+).*/INFO died \1 rc=\2/' | tee -a "$R"
echo "RESULT $([ $FAILED = 0 ] && echo LAPTOP_CHECK_PASS || echo LAPTOP_CHECK_FAIL)" | tee -a "$R"
exit $FAILED
