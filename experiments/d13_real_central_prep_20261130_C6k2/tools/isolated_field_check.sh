#!/usr/bin/env bash
# [d13 2026-11-30 Claude-06] 실차 구성의 격리 확인(시험 키, veth 가상망, 실차·Tailscale·실제 키 없음). 공용 잠금을 바깥에서 잡고 실행한다.
# 무엇을 보나: 실차용 권한 표(link_roles_real)로 만든 SROS2 Enforce 환경에서 (a) Central 쌍(central_net real_no_drive + 수신부)과 Central 그래프,
#   (b) Claude-03의 d5_edge_real.launch.py(start_sensors:=false start_base:=false use_depth:=false record:=false)가 뜨는지, 보안 거부가 없는지,
#   정적 피어로 서로 발견해 하트비트가 Central에 도착하는지. real 프로파일이라 합성 시계는 쓰지 않는다 → 시계 판정 실패·arm 불가가 **정상**이다.
# 실제 기동 스크립트(central_real_start.sh)의 앞단 검사(tailscale0·chronyc)는 건드리지 않는다. 여기서는 같은 명령줄을 시험 netns의 주소로 만든다.
# 사용: flock -n /tmp/d5-testbench-<uid>.lock isolated_field_check.sh <V6 실행 사본> <새 run id> [초(기본 45)]
# 기록: <사본>/runs/<id>/ (시험 keystore는 testkeys/ 0700 — 시험 키이며 지우지 않는다). 호스트 /dev/shm·호스트 망 무접촉(전용 tmpfs, 사설 netns).
set -u
V6="$(cd "${1:?V6 실행 사본}" && pwd)"; ID="${2:?run id}"; DUR="${3:-45}"
OUT="$V6/runs/$ID"
if [ "${D13_INNER:-0}" != 1 ]; then
  [ ! -e "$OUT" ] || { echo "이미 있음: $OUT" >&2; exit 3; }
  mkdir -p "$OUT" && chmod 700 "$OUT"
  exec env --default-signal=INT,QUIT D13_INNER=1 unshare -r -n -i -m --pid --fork --kill-child --mount-proc bash "$0" "$V6" "$ID" "$DUR" > "$OUT/runner.log" 2>&1
fi
OUT="$V6/runs/$ID"; REPO="$(cd "$V6/../.." && pwd)"; DIST="$REPO/../Capstone1_limo_distributed_20261126/capstone_ws/install/dist"
D6TOOLS="$REPO/experiments/d6_edge_nodrive_20261129_N4d2/tools"
log() { echo "$(date +%s.%N) $*" | tee -a "$OUT/events.txt"; }
ip link set lo up || exit 3
mount --make-rprivate / && mount -t tmpfs -o size=1g,mode=1777,nosuid,nodev d13-shm /dev/shm || exit 3
unshare -n sleep 900 & NETC=$!; sleep 0.3
ip link add veth_e type veth peer name veth_c; ip link set veth_c netns $NETC; ip addr add 10.77.0.1/24 dev veth_e; ip link set veth_e mtu 1280 up
CN() { nsenter -t $NETC -n --preserve-credentials "$@"; }
CN sh -c "ip link set lo up; ip addr add 10.77.0.2/24 dev veth_c; ip link set veth_c mtu 1280 up"
set +u; source /opt/ros/humble/setup.bash; source "$REPO/capstone_ws/install/setup.bash"; source "$DIST/setup.bash"; source "$V6/build_close/install/local_setup.bash"; set -u
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1
# ---- 시험 키(실차 역할 표로 생성). 값은 출력하지 않는다 ----
KS="$OUT/testkeys"; mkdir -m 700 "$KS"
python3 -I "$V6/security/make_policy_real.py" "$OUT/policy_real.xml" > "$OUT/sec_setup.log" 2>&1
( export ROS_DOMAIN_ID=220; ros2 security create_keystore "$KS/ks"; ros2 security generate_artifacts -k "$KS/ks" -p "$OUT/policy_real.xml" ) > /dev/null 2>> "$OUT/sec_setup.log"
python3 -I "$V6/security/sign_governance.py" "$KS/ks" SIGN ENCRYPT ENCRYPT "$OUT/governance_link.xml" 'rt/camera/depth/*' >> "$OUT/sec_setup.log" 2>&1
( umask 077; head -c 48 /dev/urandom > "$KS/limo-01.hmac" )
ls "$KS/ks/enclaves/d5" > "$OUT/enclaves.txt" 2>&1
# ---- 정적 피어(각자 자기 주소 + 127.0.0.1로 한정) ----
python3 -I "$V6/security/static_peer_xml.py" "$OUT/peers.base.xml" 1200 0 10.77.0.1 10.77.0.2 > /dev/null
python3 -I "$D6TOOLS/peer_xml_restrict.py" "$OUT/peers.base.xml" "$OUT/peers_edge.xml" "10.77.0.1,127.0.0.1" > /dev/null
python3 -I "$D6TOOLS/peer_xml_restrict.py" "$OUT/peers.base.xml" "$OUT/peers_central.xml" "10.77.0.2,127.0.0.1" > /dev/null
[ -s "$OUT/peers_edge.xml" ] && [ -s "$OUT/peers_central.xml" ] || { log "PEER_XML_FAILED"; exit 78; }
COMMON=(ROS_DOMAIN_ID=220 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_SECURITY_ENABLE=true ROS_SECURITY_STRATEGY=Enforce ROS_SECURITY_KEYSTORE="$KS/ks")
# [f2 결과 반영] Edge launch의 '주행 계층 프로세스가 이미 실행 중' 검사는 /proc의 모든 인자 basename을 본다. 같은 PID namespace에 있는
#   central_net의 인자값(--edge-gate-node edge_command_gate)이 걸려 거부됐다(실차에서는 Central이 LIMO에 없어 해당 없음). 그래서 Edge를 먼저 띄운다.
# ---- Edge: Claude-03의 실차 launch(센서·base 없음). launch 셸의 enclave = /d5/edge_launch ----
mkdir "$OUT/edge_run"
setsid env "${COMMON[@]}" FASTRTPS_DEFAULT_PROFILES_FILE="$OUT/peers_edge.xml" ROS_SECURITY_ENCLAVE_OVERRIDE=/d5/edge_launch ROS_LOG_DIR="$OUT/edge_roslog" \
  ros2 launch "$V6/candidate/launch/d5_edge_real.launch.py" "run_dir:=$OUT/edge_run" \
  "gate_executable:=$V6/build_close/install/limo_dist_edge/lib/limo_dist_edge/edge_command_gate" \
  "clock_reporter:=$V6/candidate/edge_link/edge_clock_reporter.py" "clock_key_file:=$KS/limo-01.hmac" \
  "watchdog_site:=$DIST/limo_robot_agent/lib/python3.10/site-packages" approval_issuer:=77 \
  start_sensors:=false start_base:=false use_depth:=false depth_mode:=disabled record:=false > "$OUT/edge_launch.log" 2>&1 & EDGE=$!; log "start edge pid=$EDGE"
sleep 10
# ---- Central 쌍(NetC namespace): central_real_start.sh와 같은 인자, 주소만 시험 값 ----
IPC_DIR="$OUT/ipc"; mkdir -m 700 "$IPC_DIR"; IPC="$IPC_DIR/s"
NET=(python3 -s -u "$V6/candidate/edge_link/central_net.py" --deploy-profile real_no_drive --ipc "$IPC" --issuer-id 77 --depth
     --clock-hmac-key-file "$KS/limo-01.hmac" --robot-id limo-01 --central-ip 10.77.0.2 --chrony-source chronyc --sensor-single-publisher
     --supervision --safety-topic /stall_detector/status_json --watchdog-topic /fleet/motion_watchdog/status --edge-gate-node edge_command_gate
     --status-file "$OUT/net_status.jsonl")
CN env "${COMMON[@]}" FASTRTPS_DEFAULT_PROFILES_FILE="$OUT/peers_central.xml" ROS_SECURITY_ENCLAVE_OVERRIDE=/d5/central_net \
  python3 -s -u "$V6/candidate/edge_link/spawn_clock_pair.py" --ingest "$V6/build_ingest/install/clock_ingest/lib/clock_ingest/clock_ingest_node" \
  --ingest-env ROS_SECURITY_ENABLE=true --ingest-env ROS_SECURITY_STRATEGY=Enforce --ingest-env "ROS_SECURITY_KEYSTORE=$KS/ks" --ingest-env ROS_SECURITY_ENCLAVE_OVERRIDE=/d5/central_clock_ingest \
  --wrap "$V6/security/secure_exec.sh" --ingest-arg=--clock-qos=reliable --ingest-log "$OUT/ingest.log" \
  --net-pid-file "$OUT/net.pid" --ingest-pid-file "$OUT/ingest.pid" -- "${NET[@]}" > "$OUT/central_net.log" 2>&1 & PAIR=$!; log "start pair pid=$PAIR"
# ---- Central 그래프(자체 lo 전용 namespace) ----
D3RUN="d14chk_$ID"
setsid env D3_DDS_PROFILE=shm_local D3_OVERLAY_SETUP="$REPO/capstone_ws/install/setup.bash" bash "$V6/candidate/central/run_isolated.sh" "$D3RUN" \
  ros2 launch "$V6/candidate/launch/d5_central.launch.py" "ipc:=$IPC" mode:=distributed_mapping_locked safety_profile:=real_no_drive nav2:=false explore:=false depth:=true \
  supervision:=true require_safety_status:=true clock_sync:=true "run_dir:=$V6/candidate/central/runs/$D3RUN" \
  "decoder_executable:=$DIST/limo_depth_codec/lib/limo_depth_codec/depth_codec" \
  "scan_core:=$REPO/experiments/overnight_integration_20261127_N9k3/deployed_reconstruct/src/limo_capstone/limo_capstone/scan_normalizer_core.py" \
  "capstone_config:=$REPO/capstone_ws/src/limo_capstone/config" \
  "tf_audit_executable:=$REPO/local_data/temporary/d3_central_audit_20261127/repo/evidence/d3-final-runtime-verify--9030ee2e26fa42549d5d4a6d5743bcc5/build/tf_audit" \
  > "$OUT/central_graph.log" 2>&1 & GRAPH=$!; log "start central_graph pid=$GRAPH"
sleep "$DUR"
# ---- 관측(읽기 전용) ----
{ echo "== alive: pair=$(kill -0 $PAIR 2>/dev/null && echo yes || echo no) graph=$(kill -0 $GRAPH 2>/dev/null && echo yes || echo no) edge=$(kill -0 $EDGE 2>/dev/null && echo yes || echo no)"
  echo "== edge ns udp"; ss -uanp 2>/dev/null | awk 'NR>1{print $4, $6}' | sort | uniq -c | head -40
  echo "== netc ns udp"; CN ss -uanp 2>/dev/null | awk 'NR>1{print $4, $6}' | sort | uniq -c | head -20
  echo "== processes"; ps -eo pid,etimes,args | grep -E "central_net|clock_ingest|edge_command_gate|watchdog_distributed|edge_watchdog_relay|stall_detector|edge_clock_reporter|central_local|goal_gate" | grep -v grep | cut -c1-150; } > "$OUT/observe.txt" 2>&1
log "stop begin"
kill -INT $EDGE 2>/dev/null; for i in $(seq 1 60); do kill -0 $EDGE 2>/dev/null || break; sleep 0.25; done; kill -0 $EDGE 2>/dev/null && { log "FORCED_STOP edge"; kill -KILL -- -$EDGE 2>/dev/null; }
kill -INT -- -$GRAPH 2>/dev/null; for i in $(seq 1 60); do kill -0 $GRAPH 2>/dev/null || break; sleep 0.25; done; kill -0 $GRAPH 2>/dev/null && { log "FORCED_STOP graph"; kill -KILL -- -$GRAPH 2>/dev/null; }
kill -INT $PAIR 2>/dev/null; for i in $(seq 1 40); do kill -0 $PAIR 2>/dev/null || break; sleep 0.25; done; kill -0 $PAIR 2>/dev/null && { log "FORCED_STOP pair"; kill -KILL $PAIR 2>/dev/null; }
kill -KILL $NETC 2>/dev/null
log "done"
