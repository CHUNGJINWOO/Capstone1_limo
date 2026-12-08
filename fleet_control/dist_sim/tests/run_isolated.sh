#!/usr/bin/env bash
# 격리 ROS 2 E2E 실행기: 비특권 user+net namespace(lo만) 안에서 Edge Gate(실제 C++) + Bridge + Adapter + 시험 클라이언트를 실행한다.
# 결과 로그는 새 run 디렉터리에만 쓴다(기존 기록 덮어쓰기 금지). 종료 시 이 실행이 띄운 프로세스만 정리하고 잔여를 검사한다.
set -eo pipefail
if [ "${1:-}" != "--inner" ]; then
  : "${DS_OUT:?DS_OUT=<새 run 디렉터리> 필요}"; [ ! -e "$DS_OUT" ] || { echo "DS_OUT 이미 존재(덮어쓰기 금지)" >&2; exit 3; }
  mkdir -p "$DS_OUT"; export DS_OUT; set +e; unshare -rn "$0" --inner; RC=$?
  # 누수 점검(탐지만, 종료하지 않음): 이 실행의 DS_OUT 값을 환경에 가진 프로세스가 남아 있는지 /proc으로 확인
  LEAK=0; for e in /proc/[0-9]*/environ; do p=${e%/environ}; p=${p#/proc/}; [ "$p" = "$$" ] && continue
    c=$(tr '\0' ' ' < /proc/$p/cmdline 2>/dev/null); case "$c" in *edge_command_gate*|*sim_link_bridge*|*central_command_adapter*|*isolated_e2e*) ;; *) continue;; esac
    { tr '\0' '\n' < "$e"; } 2>/dev/null | grep -qx "DS_OUT=$DS_OUT" && { echo "LEAK pid=$p ${c:0:100}"; LEAK=1; }; done
  echo "LEAK_CHECK=$LEAK" | tee -a "$DS_OUT/e2e.log"; exit $RC
fi
HERE="$(cd "$(dirname "$0")/.." && pwd)"; source "$HERE/env.sh"; ip link set lo up
# AF_UNIX 경로는 107자 제한 → 사용자 전용 런타임 디렉터리의 짧은 경로를 쓴다(종료 시 삭제).
export DS_HERE="$HERE" DS_CTL="${XDG_RUNTIME_DIR:-/tmp}/dsl_$$.sock"
pids=()
cleanup() { for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null || true; done; sleep 0.5; for p in "${pids[@]}"; do kill -KILL "$p" 2>/dev/null || true; done; sleep 0.3; rm -f "$DS_CTL"
  echo "--- leftover owned processes ---"; for p in "${pids[@]}"; do kill -0 "$p" 2>/dev/null && echo "ALIVE $p" || true; done; echo "(none above = clean)"; }
trap cleanup EXIT
EDGE_BIN="$DIST_WS/install/dist/limo_dist_edge/lib/limo_dist_edge/edge_command_gate"
ROS_DOMAIN_ID=$DS_EDGE_DOMAIN "$EDGE_BIN" --ros-args -p required_input_topics:="['/test/required_input']" -p required_input_types:="['std_msgs/msg/String']" -p approval_issuers:="[$DS_APPROVAL_ISSUER]" > "$DS_OUT/edge.log" 2>&1 & EP=$!; pids+=($EP)
python3 -s "$HERE/sim_link_bridge.py" --edge-domain $DS_EDGE_DOMAIN --central-domain $DS_CENTRAL_DOMAIN --ctl "$DS_CTL" > "$DS_OUT/bridge.log" 2>&1 & BP=$!; pids+=($BP)
ROS_DOMAIN_ID=$DS_CENTRAL_DOMAIN python3 -s "$HERE/central_command_adapter.py" > "$DS_OUT/adapter.log" 2>&1 & AP=$!; pids+=($AP)
export DS_PIDS="{\"edge\":$EP,\"bridge\":$BP,\"adapter\":$AP}"; sleep 2
set +e; ROS_DOMAIN_ID=$DS_CENTRAL_DOMAIN python3 -s -u "$HERE/tests/isolated_e2e.py" 2>&1 | tee "$DS_OUT/e2e.log"; RC=${PIPESTATUS[0]}
exit $RC
