#!/usr/bin/env bash
# D5 Gazebo 통합 실행기(SIMULATION 전용). 사용: run_gazebo.sh <새 run_id>
#   D5_STAGE=full(기본: 맵핑 → 저장 지도 주행) | loc(기존 저장 지도에서 위치추정·목표·취소만, D5_MAP_FROM=<이전 run 폴더> 필요, 원본은 읽기만)
#   D5_NAV_PROFILE=base|o6 · D5_AMCL_PARAMS="alpha1=0.4,..." (진단 A/B) · D5_DIAG=1(AMCL 진단 기록)
#   D5_LOC_ONLY=1: 2단계에서 저장 지도 목표 주행 대신 위치추정만 확인(driver_gz.py loconly, 로봇 정지)
#   D5_CHECKPOINT=1: 1단계 맵핑 중 주기 체크포인트를 $OUT/ckpt에 저장(기본 끔)
#   D5_WEBMAP=1: 1단계를 Fleet 웹 API 시나리오(driver_gz.py webmap)로 실행하고 저장 지도 단계는 실행하지 않는다.
#     링크 끊김 모사: $OUT/ctl/link.stop·link.cont 요청 → central_net SIGSTOP/SIGCONT(실제 네트워크 단절 아님).
#   D5_FRONTIER_EXE=<절대 경로> + D5_FRONTIER_SHA=<64자리>: 1단계 탐색에 P1 후보(frontier:=p1)를 쓴다(기본: 기존 explore_lite).
#   해시 확인은 d5_central.launch.py가 한다(다르면 시작 거부). 둘 중 하나만 주면 실행하지 않는다.
#   Edge netns(lo): 기존 dist_sim edge_gazebo.launch.py(Gazebo LIMO + 기존 Safety Gate r12 + 실제 C++ Edge Gate) · 관측 노드 · central_net
#   Local netns(D3 runner): 1단계 맵핑(SLAM+Nav2+explore+게이트) → 2단계 저장 지도 재로드(AMCL). 두 단계 사이 Edge·central_net은 유지.
# 호스트 NIC·실차 접속 없음. Gazebo transport는 127.0.0.1·전용 IGN_PARTITION. 이 실행이 만든 프로세스만 정리하고 잔류를 보고한다.
set -eo pipefail
# [Claude-05] V6 tests/gazebo/run_gazebo.sh의 사본. V6 파일은 읽기만 하고, 맵핑·저장 지도 단계만 복구 정상 경로로 바꾼다.
SELF="$(cd "$(dirname "$0")" && pwd)"; EXP="$(cd "$SELF/../../../d11_integ_v6_20261130_K2r7" && pwd)"; HERE="$EXP/tests/gazebo"; REPO="$(cd "$EXP/../.." && pwd)"
# 자식 프로세스(ROS·colcon·Gazebo)에 에이전트 세션 환경변수가 넘어가지 않게 허용 목록 환경에서 다시 시작한다.
if [ "${D5_CLEAN_ENV:-0}" != 1 ]; then D5_PASS_DISPLAY=1 exec "$EXP/tools/clean_env.sh" bash "$SELF/$(basename "$0")" "$@"; fi
if [ "${1:-}" != "--inner" ]; then
  RUN_ID="${1:?run_id}"; OUT="$EXP/runs/$RUN_ID"; [ ! -e "$OUT" ] || { echo "run 폴더 존재" >&2; exit 3; }
  mkdir -p "$OUT"; set +e; unshare -rnm "$0" --inner "$RUN_ID"; RC=$?
  LEAK=0; for e in /proc/[0-9]*/environ; do p=${e%/environ}; p=${p#/proc/}; [ "$p" = "$$" ] && continue
    { tr '\0' '\n' < "$e"; } 2>/dev/null | grep -qx "D5_RUN=$RUN_ID" && { echo "LEAK pid=$p $(tr '\0' ' ' < /proc/$p/cmdline 2>/dev/null | head -c 160)"; LEAK=1; }; done
  echo "LEAK_CHECK=$LEAK rc=$RC" | tee -a "$OUT/runner.log"; exit $RC
fi
RUN_ID="$2"; OUT="$EXP/runs/$RUN_ID"
export D5_RUN="$RUN_ID" PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
PGS=(); IPC_DIR=""
cleanup() { set +e; [ -n "${WATCH:-}" ] && kill "$WATCH" 2>/dev/null; [ -n "${NETPID:-}" ] && kill -CONT "$NETPID" 2>/dev/null; for g in "${PGS[@]}"; do kill -INT -- -$g 2>/dev/null; done; sleep 4; for g in "${PGS[@]}"; do kill -KILL -- -$g 2>/dev/null; done; [ -n "$IPC_DIR" ] && rm -rf "$IPC_DIR"; }
trap cleanup EXIT
ip link set lo up
# [Claude-05 2026-11-30] 이 실행 전용 /dev/shm(ABBA와 같은 방식): Edge 쪽 Fast DDS SHM 파일이 호스트에 남지 않게 한다.
# Edge↔Central은 netns가 다르고 AF_UNIX($IPC)로만 이어지므로 SHM 분리의 영향을 받지 않는다. 마운트 실패 시 시작하지 않는다.
mount -t tmpfs -o size=2g,mode=1777,nosuid,nodev d5gz-shm /dev/shm || { echo "전용 /dev/shm 마운트 실패" >&2; exit 3; }
IPC_DIR="$(mktemp -d /tmp/d5ipc-XXXXXX)"; chmod 700 "$IPC_DIR"; IPC="$IPC_DIR/s"
SCAN_CORE="$REPO/experiments/overnight_integration_20261127_N9k3/deployed_reconstruct/src/limo_capstone/limo_capstone/scan_normalizer_core.py"
D3EV="$REPO/local_data/temporary/d3_central_audit_20261127/repo/evidence/d3-final-runtime-verify--9030ee2e26fa42549d5d4a6d5743bcc5"
CFG="$REPO/capstone_ws/src/limo_capstone/config"
# Edge 환경은 별도 서브셸(Local 쪽 D3 runner에 도메인·LOCALHOST 설정이 새지 않게)
# exec로 바꿔 $!가 setsid한 프로세스 자체가 되게 한다(g01: 함수 서브셸의 PID를 그룹으로 종료해 Edge 프로세스가 남았다).
# [Claude-05 2026-11-30] V3의 정상 세션 종료(CloseSession) 메시지·Edge Gate는 build_close에 있다(tests/vnet/run_vnet.sh의
# CLOSE_INSTALL과 같음). 옛 dist 빌드만 쓰면 central_net이 ImportError로 끝난다(m1_o6_20261130). 메시지·실행 파일을 섞지 않는다.
export D5_REPO="$REPO" D5_CLOSE_INSTALL="$EXP/build_close/install"
export D5_EDGE_GATE="$D5_CLOSE_INSTALL/limo_dist_edge/lib/limo_dist_edge/edge_command_gate"
(cd "$D5_CLOSE_INSTALL" && sha256sum -c --quiet ../../baseline/close_install.sha256) || { echo "build_close가 기준과 다름" >&2; exit 2; }
edge_env() { exec bash -c 'set +u; source /opt/ros/humble/setup.bash; source "$0/capstone_ws/install/setup.bash"; DS_HERE_X="$0/fleet_control/dist_sim"; source "$DS_HERE_X/env.sh"; source "$D5_CLOSE_INSTALL/local_setup.bash"; export ROS_DOMAIN_ID=$DS_EDGE_DOMAIN IGN_PARTITION="d5gz_'"$$"'" IGN_IP=127.0.0.1 ROS_LOG_DIR="'"$OUT"'/ros_edge"; exec "$@"' "$REPO" "$@"; }
STAGE="${D5_STAGE:-full}"; PROFILE="${D5_NAV_PROFILE:-base}"
NAVARGS=("nav_profile:=$PROFILE"); [ -n "${D5_AMCL_PARAMS:-}" ] && NAVARGS+=("amcl_params:=$D5_AMCL_PARAMS")
# [Claude-05 2026-11-30] D5_RPP_COLLISION=true|false(비우면 launch 기본): 제어기 costmap 충돌 검사를 sim에서도 지정한다. 값 검사는 launch가 한다.
RPP=(); [ -n "${D5_RPP_COLLISION:-}" ] && RPP=("rpp_collision_check:=$D5_RPP_COLLISION"); NAVARGS+=("${RPP[@]}")
if [ "$STAGE" = loc ]; then
  # 이전 실행의 지도를 이 run 폴더로 복사한다. 맵핑 원점 = Gazebo 스폰이므로 초기 자세와 GT→map 변환은 원점(항등)이다.
  SRC="$(cd "${D5_MAP_FROM:?이전 run 폴더}" && pwd)"; mkdir -p "$OUT/maps"; cp "$SRC/maps/d5_final_map.pgm" "$SRC/maps/d5_final_map.yaml" "$OUT/maps/"
  python3 -I - "$SRC/saved_map.json" "$OUT" <<'PY'
import hashlib, json, math, os, re, sys
src, out = json.load(open(sys.argv[1])), sys.argv[2]
ver = hashlib.sha256(open(out + '/maps/d5_final_map.pgm', 'rb').read()).hexdigest()[:16]
assert ver == src['map_version'], ('map hash mismatch', ver, src['map_version'])
# 이전 D5 저장본은 free_thresh 0.25(미지 소실 결함)다. 이 run의 '사본' YAML만 0.196으로 바로잡는다(PGM·원본은 그대로).
y = open(out + '/maps/d5_final_map.yaml').read()
if os.environ.get('D5_KEEP_MAP_THRESH') != '1':
    y, n = re.subn(r'(?m)^free_thresh:.*$', 'free_thresh: 0.196', y)
    assert n == 1
    open(out + '/maps/d5_final_map.yaml', 'w').write(y)
# [Claude-05 2026-11-30] 위치 기준은 '맵핑 시작 때 스폰 = map 원점'(T 항등)이다. 저장 시점의 게이트 자세는 참값으로 쓰지 않는다.
# 원본 실행 기록에서 로봇이 움직이기 전의 게이트 자세와 참값(출발점 기준)이 모두 원점인지 확인해 함께 적는다(읽기만).
def start_alignment(run):
    XY, YAW_DEG, MIN_N = 0.05, 1.0, 5          # 0.05 m = 지도 1칸
    try:
        gt = [list(map(float, l.split(','))) for l in open(run + '/gt.csv').read().split()]
        t_move = next((g[0] for g in gt if abs(g[1]) > 0.01 or abs(g[2]) > 0.01 or abs(g[3]) > 0.01), gt[-1][0])
        poses = []
        for line in open(run + '/driver_topics.jsonl'):
            d = json.loads(line)
            loc = (d.get('data') or {}).get('localization') or {} if d.get('topic') == 'gate' else {}
            if d.get('t', 0) < t_move and loc.get('ok') and loc.get('pose'):
                poses.append(loc['pose'])
        still = [g for g in gt if g[0] < t_move]
        worst = {'pose_xy_m': max((math.hypot(p[0], p[1]) for p in poses), default=None),
                 'pose_yaw_deg': max((abs(math.degrees(p[2])) for p in poses), default=None),
                 'gt_xy_m': max((math.hypot(g[1], g[2]) for g in still), default=None),
                 'gt_yaw_deg': max((abs(math.degrees(g[3])) for g in still), default=None)}
        ok = (len(poses) >= MIN_N and len(still) >= MIN_N and worst['pose_xy_m'] <= XY and worst['gt_xy_m'] <= XY
              and worst['pose_yaw_deg'] <= YAW_DEG and worst['gt_yaw_deg'] <= YAW_DEG)
        return dict(worst, ok=ok, pose_samples=len(poses), gt_samples=len(still), limit_xy_m=XY, limit_yaw_deg=YAW_DEG)
    except (OSError, ValueError, KeyError, TypeError, IndexError) as exc:
        return {'ok': False, 'error': type(exc).__name__}
json.dump({'yaml': out + '/maps/d5_final_map.yaml', 'map_id': src['map_id'], 'map_version': ver, 'pose': [0.0, 0.0, 0.0],
           'gt': [0.0, 0.0, 0.0, 0.0, 0.0], 'T': [0.0, 0.0, 0.0], 'source_run': sys.argv[1],
           'start_alignment': start_alignment(os.path.dirname(os.path.abspath(sys.argv[1])))}, open(out + '/saved_map.json', 'w'))
PY
elif [ "$STAGE" != full ]; then echo "D5_STAGE는 full 또는 loc" >&2; exit 2; fi
{ echo "run=$RUN_ID date=$(date -Is) stage=$STAGE nav_profile=$PROFILE amcl_params=${D5_AMCL_PARAMS:-} diag=${D5_DIAG:-0} explore_s=${D5_EXPLORE_S:-120} local_reset=${D5_LOCAL_SAFETY_RESET:-0} map_from=${D5_MAP_FROM:-} loc_only=${D5_LOC_ONLY:-0} checkpoint=${D5_CHECKPOINT:-0} webmap=${D5_WEBMAP:-0} sros2=0 watchdog=0 clean_env=${D5_CLEAN_ENV:-0}"; find "$EXP/candidate/edge_link" "$EXP/candidate/gate" "$EXP/candidate/launch" "$EXP/candidate/central" "$HERE" "$EXP/tests/vnet" -maxdepth 1 -type f -print0 | sort -z | xargs -0 sha256sum
  sha256sum "$HERE/edge_gazebo_v4.launch.py" "$HERE/central_overlay.bash" "$REPO/fleet_control/tests/gazebo_web/gazebo_world.launch.py" "$REPO/experiments/safety_chain_fix_20261113/candidate_gate_r12/nodes/stall_detector_node.py" \
    "$D5_EDGE_GATE" "$EXP/baseline/close_install.sha256"; echo "close_install=$D5_CLOSE_INSTALL"; grep ' /dev/shm ' /proc/self/mountinfo; } > "$OUT/env.txt"
# 시작 전 한 번 확인(Gazebo를 띄우기 전): Edge 환경에서 필요한 메시지가 build_close에서 오고, Edge Gate가 실행 가능하며
# 라이브러리가 빠지지 않았고 메시지 라이브러리도 build_close 것이어야 한다. 하나라도 아니면 바로 끝낸다.
( edge_env timeout 30 python3 -s -B -c 'import os, limo_dist_msgs
from limo_dist_msgs.srv import ApproveDrive, CloseSession, OpenSession
assert limo_dist_msgs.__file__.startswith(os.environ["D5_CLOSE_INSTALL"] + "/"), limo_dist_msgs.__file__
print("PREFLIGHT msgs", limo_dist_msgs.__file__)' ) > "$OUT/preflight.log" 2>&1 || { echo "PREFLIGHT_FAILED 메시지 import" | tee -a "$OUT/preflight.log" >&2; exit 2; }
( edge_env bash -c 'test -x "$D5_EDGE_GATE" && ldd "$D5_EDGE_GATE" > "$1" && ! grep -q "not found" "$1" && ! grep limo_dist_msgs "$1" | grep -qv "$D5_CLOSE_INSTALL/"' x "$OUT/preflight_ldd.txt" ) >> "$OUT/preflight.log" 2>&1 || { echo "PREFLIGHT_FAILED Edge Gate" | tee -a "$OUT/preflight.log" >&2; exit 2; }
edge_env setsid ros2 launch "$HERE/edge_gazebo_v4.launch.py" > "$OUT/edge.log" 2>&1 & PGS+=($!)
edge_env setsid python3 -s -u "$HERE/edge_observer.py" "$OUT" > "$OUT/observer.log" 2>&1 & PGS+=($!)
sleep 22                                   # Gazebo·센서·Safety Gate(12 s 지연 시작) 준비
edge_env setsid python3 -s -u "$EXP/candidate/edge_link/central_net.py" --deploy-profile gazebo --ipc "$IPC" --issuer-id 9192 --sim-clock --safety-topic /stall_detector/status_json --status-file "$OUT/net_status.jsonl" > "$OUT/net.log" 2>&1 & NETPID=$!; PGS+=($NETPID)
# central_net이 죽으면 첫 점검까지 기다리지 않고 중단한다(m1에서는 약 2분 뒤에야 FAIL). 좀비도 종료로 본다.
alive() { local s; s="$(ps -o stat= -p "$1" 2>/dev/null)"; [ -n "$s" ] && [ "${s:0:1}" != Z ]; }
net_abort() { [ -f "$OUT/abort.log" ] || echo "ABORT central_net 종료 $(date -Is)" | tee "$OUT/abort.log" >&2; }
sleep 5; alive "$NETPID" || { net_abort; tail -5 "$OUT/net.log" >&2; exit 1; }
mkdir -p "$OUT/ctl"
link_ctl() { local c s; for c in stop cont; do [ -e "$OUT/ctl/link.$c" ] && [ ! -s "$OUT/ctl/link.$c.done" ] || continue
    s=STOP; [ "$c" = cont ] && s=CONT; kill -"$s" "$NETPID" && date +%s.%N > "$OUT/ctl/link.$c.done" && echo "LINK $s $(date -Is)" >> "$OUT/events.txt"; done; }
net_watch() { set +e; local n=0; while :; do link_ctl; if [ $((n % 5)) = 0 ]; then alive "$NETPID" || { net_abort; pkill -TERM -f "restore_driver.py $OUT " 2>/dev/null; }; fi; n=$((n+1)); sleep 0.2; done; }
net_watch & WATCH=$!
local_run() { local rid="$1" scen="$2"; shift 2
  set +e; D3_OVERLAY_SETUP="$HERE/central_overlay.bash" bash "$EXP/candidate/central/run_isolated.sh" "$rid" \
    bash "$SELF/local_side.sh" "$IPC" "$SELF/restore_driver.py" "$OUT" "$scen" "$@" "scan_core:=$SCAN_CORE" "capstone_config:=$CFG" "tf_audit_executable:=$D3EV/build/tf_audit"
  local rc=$?; set -e
  local d="$EXP/candidate/central/runs/$rid"; for f in launcher.log age_log.csv gate_log.jsonl d5_nav2_params.yaml; do cp "$d/$f" "$OUT/${scen}_$f" 2>/dev/null || true; done
  [ -d "$d/maps" ] && [ ! -e "$OUT/maps" ] && cp -r "$d/maps" "$OUT/maps" 2>/dev/null || true
  mv "$OUT/central.log" "$OUT/central_$scen.log" 2>/dev/null || true; mv "$OUT/driver.log" "$OUT/driver_$scen.log" 2>/dev/null || true; mv "$OUT/local_ns.txt" "$OUT/local_ns_$scen.txt" 2>/dev/null || true
  return $rc; }
RC=0
# [Claude-05] 복구 정상 경로: ① 맵핑·저장 → Central 그래프 종료(SLAM 종료) ② 새 Central에서 복구·재개. Edge·Gazebo·central_net은 유지.
[ -n "${D5_FRONTIER_EXE:-}" ] && [ -n "${D5_FRONTIER_SHA:-}" ] || { echo "D5_FRONTIER_EXE와 D5_FRONTIER_SHA 필요" >&2; exit 2; }
FRONT=(frontier:=p1 "frontier_executable:=$D5_FRONTIER_EXE" "frontier_sha256:=$D5_FRONTIER_SHA")
echo "frontier=p1 exe=$D5_FRONTIER_EXE sha256=$(sha256sum "$D5_FRONTIER_EXE" | cut -d' ' -f1) restore_flow=1" >> "$OUT/env.txt"
sha256sum "$SELF/run_restore_flow.sh" "$SELF/restore_driver.py" "$SELF/local_side.sh" "$EXP/candidate/launch/d5_central.launch.py" "$EXP/candidate/gate/goal_gate_core.py" >> "$OUT/env.txt"
GARGS=(mode:=gazebo_distributed explore:=true require_safety_status:=true safety_profile:=gazebo "nav_profile:=$PROFILE" "${RPP[@]}" "${FRONT[@]}")
local_run "$RUN_ID-save" restore_save "${GARGS[@]}" checkpoint:=true "checkpoint_dir:=$OUT/ckpt1" || RC=1
if [ -f "$OUT/save1_state.json" ]; then
  sleep 3
  echo "central_stopped_between $(date -Is)" >> "$OUT/events.txt"
  local_run "$RUN_ID-resume" restore_resume "${GARGS[@]}" checkpoint:=true "checkpoint_dir:=$OUT/ckpt2" || RC=1
else
  echo "SKIP restore_resume: save1_state.json 없음" | tee -a "$OUT/events.txt"; RC=1
fi
[ ! -f "$OUT/abort.log" ] || RC=1
exit $RC
