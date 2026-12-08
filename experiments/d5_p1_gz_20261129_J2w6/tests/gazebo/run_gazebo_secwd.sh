#!/usr/bin/env bash
# 보안(SROS2 Enforce) + 분산 Motion Watchdog 후보의 Gazebo 통합 실행기(SIMULATION 전용). 사용: run_gazebo_secwd.sh <새 run_id>
#   단계: map(맵핑·저장) → nav(저장 지도 재로드·위치추정·목표·취소) → fault(장애 주입·재구동 차단). D5_STAGES="map nav fault"로 고른다.
#   fault만 다시: D5_STAGES=fault D5_MAP_FROM=<이전 run 폴더> (지도·좌표 사본만 사용, 원본은 읽기만)
#   Edge netns(lo + 사설 /dev/shm): Gazebo LIMO + 중계 + Motion Watchdog(설치본) + Safety Gate r12 + C++ Edge Gate + 관측 + central_net
#   Local netns(D3 runner): 기존 Central 그래프 + Fleet Server + Robot Agent
# 키 저장소는 /tmp 0700에 만들고 종료 때 삭제한다. 호스트 NIC·실차 접속 없음. 이 실행이 만든 프로세스만 정리한다.
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; EXP="$(cd "$HERE/../.." && pwd)"; REPO="$(cd "$EXP/../.." && pwd)"
if [ "${D5_CLEAN_ENV:-0}" != 1 ]; then D5_PASS_DISPLAY=1 exec "$EXP/tools/clean_env.sh" bash "$HERE/$(basename "$0")" "$@"; fi
if [ "${1:-}" != "--inner" ]; then
  RUN_ID="${1:?run_id}"; OUT="$EXP/runs/$RUN_ID"; [ ! -e "$OUT" ] || { echo "run 폴더 존재" >&2; exit 3; }
  mkdir -p "$OUT/ctl" "$OUT/ctl_local"; set +e; unshare -rnm "$0" --inner "$RUN_ID"; RC=$?
  LEAK=0; for e in /proc/[0-9]*/environ; do p=${e%/environ}; p=${p#/proc/}; [ "$p" = "$$" ] && continue
    { tr '\0' '\n' < "$e"; } 2>/dev/null | grep -qx "D5_RUN=$RUN_ID" && { echo "LEAK pid=$p $(tr '\0' ' ' < /proc/$p/cmdline 2>/dev/null | head -c 160)"; LEAK=1; }; done
  echo "LEAK_CHECK=$LEAK rc=$RC" | tee -a "$OUT/runner.log"; exit $RC
fi
RUN_ID="$2"; OUT="$EXP/runs/$RUN_ID"
export D5_RUN="$RUN_ID" PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
PGS=(); IPC_DIR=""; SEC=""
cleanup() { set +e; for g in "${PGS[@]}"; do kill -INT -- -$g 2>/dev/null; done; sleep 4; for g in "${PGS[@]}"; do kill -KILL -- -$g 2>/dev/null; done; [ -n "$IPC_DIR" ] && rm -rf "$IPC_DIR"; [ -n "$SEC" ] && rm -rf "$SEC"; }
trap cleanup EXIT
mount -t tmpfs -o size=512m tmpfs /dev/shm
ip link set lo up
IPC_DIR="$(mktemp -d /tmp/d5ipc-XXXXXX)"; chmod 700 "$IPC_DIR"; IPC="$IPC_DIR/s"
SEC="$(mktemp -d /tmp/d5sec-XXXXXX)"; chmod 700 "$SEC"
python3 -I "$HERE/gz_policy.py" "$OUT/policy_gz.xml" > "$OUT/sec_setup.log"
( set +u; source /opt/ros/humble/setup.bash; source "$REPO/../Capstone1_limo_distributed_20261126/capstone_ws/install/dist/setup.bash"
  export ROS_DOMAIN_ID=191; ros2 security create_keystore "$SEC/ks"; ros2 security generate_artifacts -k "$SEC/ks" -p "$OUT/policy_gz.xml" ) > /dev/null 2>> "$OUT/sec_setup.log"
python3 -I "$EXP/security/sign_governance.py" "$SEC/ks" SIGN ENCRYPT ENCRYPT "$OUT/governance_gz.xml" 'rt/camera/depth/*' >> "$OUT/sec_setup.log"
# 전송 설정은 바꾸지 않는다(같은 netns의 loopback). secure_exec가 요구하는 프로파일 파일로 빈 참가자 프로파일을 둔다.
printf '<?xml version="1.0" encoding="UTF-8"?>\n<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"><participant profile_name="d5gz" is_default_profile="true"><rtps/></participant></profiles>\n' > "$OUT/profile_gz.xml"
SCAN_CORE="$REPO/experiments/overnight_integration_20261127_N9k3/deployed_reconstruct/src/limo_capstone/limo_capstone/scan_normalizer_core.py"
D3EV="$REPO/local_data/temporary/d3_central_audit_20261127/repo/evidence/d3-final-runtime-verify--9030ee2e26fa42549d5d4a6d5743bcc5"
CFG="$REPO/capstone_ws/src/limo_capstone/config"
WD_SITE="$REPO/../Capstone1_limo_distributed_20261126/capstone_ws/install/dist/limo_robot_agent/lib/python3.10/site-packages"
# Edge 환경은 별도 서브셸(Local 쪽에 도메인·보안 설정이 새지 않게). 기본 enclave는 시뮬레이션용 /d5/sim, 링크 역할은 프로세스별로 덮어쓴다.
edge_env() { local role="$1"; shift; exec bash -c 'set +u; source /opt/ros/humble/setup.bash; source "$0/capstone_ws/install/setup.bash"; DS_HERE_X="$0/fleet_control/dist_sim"; source "$DS_HERE_X/env.sh"; export ROS_DOMAIN_ID=$DS_EDGE_DOMAIN IGN_PARTITION="d5gz_'"$$"'" IGN_IP=127.0.0.1 ROS_LOG_DIR="'"$OUT"'/ros_edge" ROS_SECURITY_ENABLE=true ROS_SECURITY_STRATEGY=Enforce ROS_SECURITY_KEYSTORE="'"$SEC"'/ks" ROS_SECURITY_ENCLAVE_OVERRIDE="/d5/'"$role"'" FASTRTPS_DEFAULT_PROFILES_FILE="'"$OUT"'/profile_gz.xml"; exec "$@"' "$REPO" "$@"; }
SECX="$EXP/security/secure_exec.sh"
STAGES="${D5_STAGES:-map nav fault}"
# 저장 지도 단계의 시험용 탐색 설정(기존 run_gazebo.sh와 같은 인자). 기본값을 바꾸지 않는다.
NAVARGS=("nav_profile:=${D5_NAV_PROFILE:-base}"); [ -n "${D5_AMCL_PARAMS:-}" ] && NAVARGS+=("amcl_params:=$D5_AMCL_PARAMS")
if [[ " $STAGES " != *" map "* ]]; then
  SRC="$(cd "${D5_MAP_FROM:?이전 run 폴더}" && pwd)"; mkdir -p "$OUT/maps"; cp "$SRC/maps/d5_final_map.pgm" "$SRC/maps/d5_final_map.yaml" "$OUT/maps/"
  python3 -I - "$SRC/saved_map.json" "$OUT" <<'PY'
import json, sys
d, out = json.load(open(sys.argv[1])), sys.argv[2]
d['yaml'] = out + '/maps/d5_final_map.yaml'
d.update(pose=[0.0, 0.0, 0.0], gt=[0.0, 0.0, 0.0, 0.0, 0.0], T=[0.0, 0.0, 0.0], source_run=sys.argv[1])
json.dump(d, open(out + '/saved_map.json', 'w'))
PY
fi
{ echo "run=$RUN_ID date=$(date -Is) stages=$STAGES explore_s=${D5_EXPLORE_S:-120} map_from=${D5_MAP_FROM:-} nav_profile=${D5_NAV_PROFILE:-base} amcl_params=${D5_AMCL_PARAMS:-} security=1 watchdog_chain=1"
  find "$EXP/candidate/edge_link" "$EXP/candidate/gate" "$EXP/candidate/launch" "$EXP/candidate/central" "$HERE" "$EXP/tests/vnet" "$EXP/security" -maxdepth 1 -type f -print0 | sort -z | xargs -0 sha256sum
  sha256sum "$REPO/fleet_control/tests/gazebo_web/gazebo_world.launch.py" "$REPO/experiments/safety_chain_fix_20261113/candidate_gate_r12/nodes/stall_detector_node.py" "$WD_SITE/limo_robot_agent/motion_watchdog.py" \
    "$REPO/../Capstone1_limo_distributed_20261126/capstone_ws/install/dist/limo_dist_edge/lib/limo_dist_edge/edge_command_gate"; } > "$OUT/env.txt"
bg() { local name="$1"; shift; "$@" > "$OUT/$name.log" 2>&1 & PGS+=($!); echo $! > "$OUT/$name.pid"; }
bg edge edge_env sim setsid ros2 launch "$HERE/edge_gazebo_secwd.launch.py"
bg observer edge_env sim setsid python3 -s -u "$HERE/edge_observer_secwd.py" "$OUT"
sleep 22                                   # Gazebo·센서·Safety Gate(12 s 지연 시작) 준비
start_relay() { edge_env relay setsid "$SECX" python3 -s -u "$EXP/candidate/edge_link/edge_watchdog_relay.py" >> "$OUT/relay.log" 2>&1 & PGS+=($!); echo $! > "$OUT/relay.pid"; }
start_wd() { edge_env watchdog setsid "$SECX" env PYTHONPATH_PREFIX="$WD_SITE" bash -c 'export PYTHONPATH="$PYTHONPATH_PREFIX:$PYTHONPATH"; exec "$@"' x python3 -s -u "$EXP/candidate/edge_link/watchdog_distributed.py" --ros-args \
    -p input_publisher_nodes:="['edge_command_gate']" -p speed_clamp:=true -p mode_gate:=false \
    -p speed_limit_publisher_nodes:="['d5_edge_supervision']" -p speed_limit_state_path:="$OUT/wd_speed_limits.json" >> "$OUT/watchdog.log" 2>&1 & PGS+=($!); echo $! > "$OUT/wd.pid"; }
start_relay; start_wd
bg net edge_env central_net setsid "$SECX" python3 -s -u "$EXP/candidate/edge_link/central_net.py" --ipc "$IPC" --issuer-id 9192 --sim-clock --supervision --safety-topic /stall_detector/status_json --status-file "$OUT/net_status.jsonl"
ctl_poll() { local f; for f in "$OUT"/ctl/*.cmd; do [ -e "$f" ] || continue
    case "$(basename "$f")" in
      relay_kill.*) kill -KILL -- -"$(cat "$OUT/relay.pid")" 2>/dev/null || true;;
      relay_start.*) start_relay;;
      local_reset.*) ( edge_env operator_local timeout 20 "$SECX" python3 -s "$HERE/local_reset.py" >> "$OUT/local_reset.log" 2>&1 ) &;;
    esac; echo "$(date +%s.%N) $(basename "$f")" >> "$OUT/events.txt"; mv "$f" "$f.done"; done; }
local_run() { local rid="$1" scen="$2"; shift 2
  D3_OVERLAY_SETUP="$REPO/capstone_ws/install/setup.bash" bash "$EXP/candidate/central/run_isolated.sh" "$rid" \
    bash "$HERE/local_side_secwd.sh" "$IPC" "$HERE/driver_gz_secwd.py" "$OUT" "$scen" "$@" supervision:=true require_safety_status:=true "scan_core:=$SCAN_CORE" "capstone_config:=$CFG" "tf_audit_executable:=$D3EV/build/tf_audit" &
  local lp=$!; PGS+=($lp)
  while kill -0 $lp 2>/dev/null; do ctl_poll; sleep 0.05; done
  set +e; wait $lp; local rc=$?; set -e
  local d="$EXP/candidate/central/runs/$rid"; for f in launcher.log age_log.csv gate_log.jsonl d5_nav2_params.yaml; do cp "$d/$f" "$OUT/${scen}_$f" 2>/dev/null || true; done
  [ -d "$d/maps" ] && [ ! -e "$OUT/maps" ] && cp -r "$d/maps" "$OUT/maps" 2>/dev/null || true
  mv "$OUT/central.log" "$OUT/central_$scen.log" 2>/dev/null || true; mv "$OUT/driver.log" "$OUT/driver_$scen.log" 2>/dev/null || true; mv "$OUT/local_ns.txt" "$OUT/local_ns_$scen.txt" 2>/dev/null || true
  for f in fleet_server fleet_agent; do mv "$OUT/$f.log" "$OUT/${f}_$scen.log" 2>/dev/null || true; done
  return $rc; }
RC=0
if [[ " $STAGES " == *" map "* ]]; then local_run "$RUN_ID-map" map mode:=gazebo_distributed explore:=true || RC=1; fi
for SC in nav fault; do
  [[ " $STAGES " == *" $SC "* ]] || continue
  [ -f "$OUT/saved_map.json" ] || { echo "저장 지도 없음 → $SC 건너뜀" | tee -a "$OUT/runner.log"; RC=1; continue; }
  Y=$(python3 -I -c 'import json,sys;print(json.load(open(sys.argv[1]))["yaml"])' "$OUT/saved_map.json")
  I=$(python3 -I -c 'import json,sys;print(json.load(open(sys.argv[1]))["map_id"])' "$OUT/saved_map.json")
  V=$(python3 -I -c 'import json,sys;print(json.load(open(sys.argv[1]))["map_version"])' "$OUT/saved_map.json")
  sleep 3
  local_run "$RUN_ID-$SC" "$SC" mode:=gazebo_navigation "map_yaml:=$Y" "map_id:=$I" "map_version:=r$V" "${NAVARGS[@]}" || RC=1
done
for n in edge relay wd net observer; do [ -f "$OUT/$n.pid" ] && { p="$(cat "$OUT/$n.pid")"; echo "$n pid=$p alive=$([ -d /proc/$p ] && echo yes || echo no)"; }; done > "$OUT/alive_at_end.txt"
exit $RC
