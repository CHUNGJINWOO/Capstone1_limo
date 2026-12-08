#!/usr/bin/env bash
# 분산 SIMULATION 프로파일 실행 진입점 (claude-02, 2026-11-26). SIMULATION 전용 — 실차·실차 launch·/cmd_vel 무관.
#   up <새 RUN_DIR>   : Edge(도메인 191: Gazebo LIMO + Edge Gate + 기존 Safety Gate) · Sim Link Bridge · Central Adapter(도메인 192) 기동
#   status <RUN_DIR>  : 등록 프로세스 그룹 생존·Adapter 상태 1회 출력
#   down <RUN_DIR>    : 이 실행이 등록한 프로세스 그룹만 INT→KILL 정리 후 잔여 검사(다른 세션 프로세스는 건드리지 않음)
#   leaks <RUN_DIR>   : DS_OUT=<RUN_DIR> 환경을 가진 잔여 프로세스 탐지(종료하지 않음)
# 운영자 재승인(시험용): ROS_DOMAIN_ID=192 ros2 service call /central/approve_resume std_srvs/srv/Trigger
#   웹에서는 표시만 한다(승인 경로는 제안 CP-G07). Edge 래치 해제는 Edge 도메인의 /edge/reset_latch(로컬 운영자) 몫.
# 호스트 lo 위에서 ROS_LOCALHOST_ONLY=1로 실행한다(브라우저·RViz 관찰용). 장애 주입 E2E는 netns 격리판 tests/run_gazebo.sh를 쓴다.
set -eo pipefail
CMD=${1:-}; RUN=${2:-}; HERE="$(cd "$(dirname "$0")" && pwd)"; REPO="$(cd "$HERE/../.." && pwd)"
[ -n "$CMD" ] && [ -n "$RUN" ] || { sed -n 2,10p "$0"; exit 2; }
RUN="$(realpath -m -- "$RUN")"
# 기록된 PGID는 재사용될 수 있다. 그룹 안에 DS_OUT=<이 RUN> 환경을 가진 프로세스가 있을 때만 이 실행의 것으로 본다.
owned() { local p; for p in $(pgrep -g "$1" 2>/dev/null); do { tr '\0' '\n' < "/proc/$p/environ"; } 2>/dev/null | grep -qx "DS_OUT=$RUN" && return 0; done; return 1; }
signal_owned() { local sig=$1 name g; while read -r name g; do if owned "$g"; then kill -"$sig" -- -"$g" 2>/dev/null || true; fi; done < "$RUN/pgids"; }
envsetup() { set +u; source /opt/ros/humble/setup.bash; source "$REPO/capstone_ws/install/setup.bash"; source "$HERE/env.sh"; }
alive() { local n=0; while read -r name g; do kill -0 -- -"$g" 2>/dev/null && { echo "ALIVE $name pgid=$g"; n=$((n+1)); } || echo "DEAD  $name pgid=$g"; done < "$RUN/pgids"; return 0; }
case "$CMD" in
  up)
    [ ! -e "$RUN" ] || { echo "RUN_DIR 이미 존재(덮어쓰기 금지): $RUN" >&2; exit 3; }
    envsetup
    # 기동 전 필수 파일 확인(없으면 Safety Gate 없이 "started"가 출력될 수 있다)
    for f in "${GATE_SCRIPT:-$REPO/experiments/safety_chain_fix_20261113/candidate_gate_r12/nodes/stall_detector_node.py}" \
             "$DIST_WS/install/dist/limo_dist_edge/lib/limo_dist_edge/edge_command_gate"; do
      [ -f "$f" ] || { echo "필수 파일 없음: $f" >&2; exit 5; }; done
    mkdir -p "$RUN"; : > "$RUN/pgids"
    for d in $DS_EDGE_DOMAIN $DS_CENTRAL_DOMAIN; do   # 같은 도메인에 다른 노드가 있으면 중단(남의 그래프와 섞이지 않게)
      n=$(ROS_DOMAIN_ID=$d timeout 8 ros2 node list --no-daemon 2>/dev/null | wc -l || true)
      [ "${n:-0}" = "0" ] || { echo "ROS_DOMAIN_ID=$d 에 이미 노드 $n 개 — 중단" >&2; exit 4; }; done
    export DS_OUT="$RUN" IGN_PARTITION="dsgz_${DS_EDGE_DOMAIN}_$$" IGN_IP=127.0.0.1 ROS_LOG_DIR="$RUN/roslog"
    start() { local name=$1; shift; setsid "$@" > "$RUN/$name.log" 2>&1 & echo "$name $!" >> "$RUN/pgids"; }
    ROS_DOMAIN_ID=$DS_EDGE_DOMAIN start edge ros2 launch "$HERE/launch/edge_gazebo.launch.py"
    start bridge python3 -s "$HERE/sim_link_bridge.py" --edge-domain $DS_EDGE_DOMAIN --central-domain $DS_CENTRAL_DOMAIN --ctl "${XDG_RUNTIME_DIR:-/tmp}/dsl_run_$$.sock"
    ROS_DOMAIN_ID=$DS_CENTRAL_DOMAIN start adapter python3 -s "$HERE/central_command_adapter.py"
    echo "${XDG_RUNTIME_DIR:-/tmp}/dsl_run_$$.sock" > "$RUN/ctl_path"
    sleep 3
    while read -r name g; do
      owned "$g" || { echo "기동 실패: $name 프로세스가 종료됨 ($RUN/$name.log). 나머지를 정리합니다." >&2; signal_owned INT; sleep 4; signal_owned KILL; exit 6; }
    done < "$RUN/pgids"
    # 아래 문구는 세 프로세스가 살아 있다는 뜻일 뿐이며, Safety Gate 준비(GATE_DELAY_S 뒤)는 status·로그로 확인한다.
    echo "started: $RUN (edge=$DS_EDGE_DOMAIN central=$DS_CENTRAL_DOMAIN, IGN_PARTITION=$IGN_PARTITION). 시작 상태는 항상 미승인." ;;
  status)
    alive; envsetup; ROS_DOMAIN_ID=$DS_CENTRAL_DOMAIN timeout 5 ros2 topic echo --once /central/adapter_status_json 2>/dev/null | head -3 || echo "(adapter status 없음)" ;;
  down)
    [ -f "$RUN/pgids" ] || { echo "pgids 없음: $RUN" >&2; exit 2; }
    signal_owned INT; sleep 4
    signal_owned KILL; sleep 0.5
    rm -f "$(cat "$RUN/ctl_path" 2>/dev/null)"; alive; "$0" leaks "$RUN" ;;
  leaks)
    L=0; for e in /proc/[0-9]*/environ; do p=${e%/environ}; p=${p#/proc/}; [ "$p" = "$$" ] && continue
      c=$( { tr '\0' ' ' < /proc/$p/cmdline; } 2>/dev/null ) || continue; [ -n "$c" ] || continue
      case "$c" in *run_dist_sim.sh*) continue;; esac
      { tr '\0' '\n' < "$e"; } 2>/dev/null | grep -qx "DS_OUT=$RUN" && { echo "LEAK pid=$p ${c:0:120}"; L=1; }; done
    echo "LEAK_CHECK=$L" ;;
  *) echo "unknown command: $CMD" >&2; exit 2 ;;
esac
