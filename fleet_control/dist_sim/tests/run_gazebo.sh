#!/usr/bin/env bash
# Gazebo 격리 E2E 실행기 (SIMULATION 전용). 비특권 netns(lo만) + 승인 도메인 191/192 + 고유 IGN_PARTITION.
# 이 실행이 띄운 프로세스 그룹만 정리하고, 끝난 뒤 /proc 환경 변수로 누수를 탐지(종료하지 않음)한다. 결과는 새 DS_OUT에만 쓴다.
set -eo pipefail
if [ "${1:-}" != "--inner" ]; then
  : "${DS_OUT:?DS_OUT=<새 run 디렉터리> 필요}"; [ ! -e "$DS_OUT" ] || { echo "DS_OUT 이미 존재(덮어쓰기 금지)" >&2; exit 3; }
  mkdir -p "$DS_OUT"; export DS_OUT; set +e; unshare -rn "$0" --inner; RC=$?
  LEAK=0; for e in /proc/[0-9]*/environ; do p=${e%/environ}; p=${p#/proc/}
    c=$( { tr '\0' ' ' < /proc/$p/cmdline; } 2>/dev/null ) || continue; [ -n "$c" ] || continue
    case "$c" in *run_gazebo.sh*) continue;; esac   # 이 실행기 자신(외부 timeout/bash)은 누수가 아님
    { tr '\0' '\n' < "$e"; } 2>/dev/null | grep -qx "DS_OUT=$DS_OUT" && { echo "LEAK pid=$p ${c:0:120}"; LEAK=1; }; done
  echo "LEAK_CHECK=$LEAK" | tee -a "$DS_OUT/e2e.log"; exit $RC
fi
HERE="$(cd "$(dirname "$0")/.." && pwd)"; REPO="$(cd "$HERE/../.." && pwd)"
set +u; source /opt/ros/humble/setup.bash; source "$REPO/capstone_ws/install/setup.bash"; source "$HERE/env.sh"; ip link set lo up
export DS_HERE="$HERE" DS_CTL="${XDG_RUNTIME_DIR:-/tmp}/dsg_$$.sock" IGN_PARTITION="dsgz_${DS_EDGE_DOMAIN}_$$" IGN_IP=127.0.0.1 ROS_LOG_DIR="$DS_OUT/roslog"
pgids=()
start() { local name=$1; shift; setsid "$@" > "$DS_OUT/$name.log" 2>&1 & pgids+=($!); echo $! ; }
cleanup() { for g in "${pgids[@]}"; do kill -INT -- -$g 2>/dev/null || true; done; sleep 3; for g in "${pgids[@]}"; do kill -KILL -- -$g 2>/dev/null || true; done; sleep 0.5; rm -f "$DS_CTL"; }
trap cleanup EXIT
EP=$(ROS_DOMAIN_ID=$DS_EDGE_DOMAIN start edge ros2 launch "$HERE/launch/edge_gazebo.launch.py")
BP=$(start bridge python3 -s "$HERE/sim_link_bridge.py" --edge-domain $DS_EDGE_DOMAIN --central-domain $DS_CENTRAL_DOMAIN --ctl "$DS_CTL")
AP=$(ROS_DOMAIN_ID=$DS_CENTRAL_DOMAIN start adapter python3 -s "$HERE/central_command_adapter.py")
pgids+=($EP $BP $AP); export DS_PIDS="{\"edge\":$EP,\"bridge\":$BP,\"adapter\":$AP}"
set +e; ROS_DOMAIN_ID=$DS_CENTRAL_DOMAIN python3 -s -u "$HERE/tests/gazebo_e2e.py" 2>&1 | tee "$DS_OUT/e2e.log"; exit ${PIPESTATUS[0]}
