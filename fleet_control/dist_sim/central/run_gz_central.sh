#!/usr/bin/env bash
# Distributed Gazebo 단계 시험 실행기 (SIMULATION 전용, netns lo만, 승인 도메인 191/192).
#   STAGE=sensors|slam|nav|explore  DS_OUT=<새 run 디렉터리>  [DIST_WS=<고정 Edge 계약 wsview>]  run_gz_central.sh
# Edge(191): edge_gazebo.launch.py — Central(192): Adapter + central_autonomy.launch.py — 사이: Sim Link Bridge(egress 목록 고정).
# 이 실행이 만든 프로세스 그룹만 정리하고, 끝나면 DS_OUT 환경을 가진 잔여 프로세스를 탐지(종료하지 않음)한다.
set -eo pipefail
if [ "${1:-}" != "--inner" ]; then
  : "${DS_OUT:?DS_OUT 필요}" "${STAGE:?STAGE 필요}"; [ ! -e "$DS_OUT" ] || { echo "DS_OUT 이미 존재(덮어쓰기 금지)" >&2; exit 3; }
  mkdir -p "$DS_OUT"; export DS_OUT STAGE; set +e; unshare -rn "$0" --inner; RC=$?
  LEAK=0; for e in /proc/[0-9]*/environ; do p=${e%/environ}; p=${p#/proc/}
    c=$( { tr '\0' ' ' < /proc/$p/cmdline; } 2>/dev/null ) || continue; [ -n "$c" ] || continue
    case "$c" in *run_gz_central.sh*) continue;; esac
    { tr '\0' '\n' < "$e"; } 2>/dev/null | grep -qx "DS_OUT=$DS_OUT" && { echo "LEAK pid=$p ${c:0:120}"; LEAK=1; }; done
  echo "LEAK_CHECK=$LEAK" | tee -a "$DS_OUT/e2e.log"; exit $RC
fi
HERE="$(cd "$(dirname "$0")/.." && pwd)"; REPO="$(cd "$HERE/../.." && pwd)"
set +u; source /opt/ros/humble/setup.bash; source "$REPO/capstone_ws/install/setup.bash"; source "$HERE/env.sh"; ip link set lo up
export DS_HERE="$HERE" DS_CTL="${XDG_RUNTIME_DIR:-/tmp}/dsc_$$.sock" IGN_PARTITION="dsgc_${DS_EDGE_DOMAIN}_$$" IGN_IP=127.0.0.1 ROS_LOG_DIR="$DS_OUT/roslog"
case "$STAGE" in sensors) S=0 N=0 X=0;; slam) S=1 N=0 X=0;; nav) S=1 N=1 X=0;; explore) S=1 N=1 X=1;; *) echo "bad STAGE" >&2; exit 2;; esac
{ echo "stage=$STAGE"; echo "DIST_WS=$DIST_WS"; sha256sum "$DIST_WS/install/dist/limo_dist_edge/lib/limo_dist_edge/edge_command_gate"; date -Is; } > "$DS_OUT/env.txt"
pgids=()
cleanup() { for g in "${pgids[@]}"; do kill -INT -- -$g 2>/dev/null || true; done; sleep 4; for g in "${pgids[@]}"; do kill -KILL -- -$g 2>/dev/null || true; done; sleep 0.5; rm -f "$DS_CTL"; }
trap cleanup EXIT
EGRESS=(--egress /scan:sensor_msgs/msg/LaserScan:sensor --egress /tf:tf2_msgs/msg/TFMessage:reliable --egress /tf_static:tf2_msgs/msg/TFMessage:static
        --egress /clock:rosgraph_msgs/msg/Clock:sensor --egress /odom_nav2:nav_msgs/msg/Odometry:reliable)
ROS_DOMAIN_ID=$DS_EDGE_DOMAIN setsid ros2 launch "$HERE/launch/edge_gazebo.launch.py" > "$DS_OUT/edge.log" 2>&1 & EP=$!; pgids+=($EP)
setsid python3 -s "$HERE/sim_link_bridge.py" --edge-domain $DS_EDGE_DOMAIN --central-domain $DS_CENTRAL_DOMAIN --ctl "$DS_CTL" "${EGRESS[@]}" > "$DS_OUT/bridge.log" 2>&1 & BP=$!; pgids+=($BP)
ROS_DOMAIN_ID=$DS_CENTRAL_DOMAIN setsid python3 -s "$HERE/central_command_adapter.py" > "$DS_OUT/adapter.log" 2>&1 & AP=$!; pgids+=($AP)
if [ "$S$N$X" != "000" ]; then
  ROS_DOMAIN_ID=$DS_CENTRAL_DOMAIN CENTRAL_SLAM=$S CENTRAL_NAV2=$N CENTRAL_EXPLORE=$X setsid ros2 launch "$HERE/central/central_autonomy.launch.py" > "$DS_OUT/central.log" 2>&1 & CP=$!; pgids+=($CP)
fi
export DS_PIDS="{\"edge\":$EP,\"bridge\":$BP,\"adapter\":$AP}"
set +e; ROS_DOMAIN_ID=$DS_CENTRAL_DOMAIN python3 -s -u "$HERE/central/central_e2e.py" 2>&1 | tee "$DS_OUT/e2e.log"; exit ${PIPESTATUS[0]}
