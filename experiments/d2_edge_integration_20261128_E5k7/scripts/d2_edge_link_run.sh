#!/usr/bin/env bash
# D2 Edge↔Central 실제 링크 위 Edge Command Gate 계약 시험 러너 (D1 vnet4_run.sh 의 망 구성을 재사용: 비특권 user+net namespace, veth, netem, MTU 1280).
# 사용: d2_edge_link_run.sh <새 출력 폴더> [netem 문자열, 기본 none]
# Edge ns(현재): Discovery Server·가짜 센서·C++ edge_command_gate(원본 install/dist, 무수정, 해시 기록)·관찰자. Central ns: 시나리오 드라이버.
# 모든 프로세스 taskset 12-23(D3 검증과 코어 분리). 호스트 NIC·Wi-Fi·Tailscale·sudo·호스트 sysctl 변경 없음. 종료 시 잔류 프로세스 점검.
set -eo pipefail
if [ "${1:-}" != "--inner" ]; then OUTA="${1:?출력 폴더}"; [ ! -e "$OUTA" ] || { echo "출력 폴더가 이미 있음(덮어쓰기 금지)" >&2; exit 3; }; mkdir -p "$OUTA"; exec unshare -rn "$0" --inner "$OUTA" "${2:-none}"; fi
OUT="$2"; NETEM="$3"; HERE="$(cd "$(dirname "$0")" && pwd)"; D2="$(cd "$HERE/.." && pwd)"; TS="taskset -c ${TASKSET_CPUS:-12-23}"
VN='/home/USER_NAME/school/2026-2/Capstone1_limo_distributed_20261126/scripts/distributed'; source "$VN/edge_gate/common.sh"; source "$WS/install/dist/setup.bash"
GATE="$WS/install/dist/limo_dist_edge/lib/limo_dist_edge/edge_command_gate"
ip link set lo up; unshare -n sleep 400 & C=$!; sleep 0.3
ip link add veth_e type veth peer name veth_c; ip link set veth_c netns $C; ip addr add 10.77.0.1/24 dev veth_e; ip link set veth_e up; ip link set veth_e mtu 1280
CN() { nsenter -t $C -n --preserve-credentials "$@"; }
CN sh -c "ip link set lo up; ip addr add 10.77.0.2/24 dev veth_c; ip link set veth_c up; ip link set veth_c mtu 1280"
[ "$NETEM" = none ] || { tc qdisc add dev veth_e root netem $NETEM; CN tc qdisc add dev veth_c root netem $NETEM; }
export ROS_DOMAIN_ID=220 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE="$D2/config/fastdds_d2_combined_mtu1200.xml" ROS_DISCOVERY_SERVER="10.77.0.1:11811" D2_OUT="$OUT" PYTHONNOUSERSITE=1
{ echo "NETEM=$NETEM"; sha256sum "$GATE" "$FASTRTPS_DEFAULT_PROFILES_FILE" "$D2/config/edge_gate_d2_link.yaml" "$HERE/d2_edge_link_nodes.py" | cut -c1-16,65-; } > "$OUT/env.txt"
: > "$OUT/edge_out.csv"; : > "$OUT/edge_status.jsonl"; : > "$OUT/link_events.txt"; mkfifo "$OUT/ctl.fifo"
P=""; ( exec $TS fast-discovery-server -i 0 -l 10.77.0.1 -p 11811 > "$OUT/discovery_server.log" 2>&1 ) & P="$!"; sleep 1.5
( exec $TS python3 -s -u "$HERE/d2_edge_link_nodes.py" sensors > "$OUT/sensors.log" 2>&1 ) & P="$P $!"
( exec $TS python3 -s -u "$HERE/d2_edge_link_nodes.py" observer > "$OUT/observer.log" 2>&1 ) & P="$P $!"
start_gate() { ( exec $TS "$GATE" --ros-args --params-file "$D2/config/edge_gate_d2_link.yaml" >> "$OUT/gate.log" 2>&1 ) & GP=$!; echo $GP > "$OUT/gate.pid"; echo "gate start pid=$GP $(date +%s.%N)" >> "$OUT/link_events.txt"; }   # PID 를 파일에 둔다: FIFO 서브셸에서 재시작한 Gate 를 바깥 정리 코드가 알 수 있게(이전 실행에서 고아가 남았다)
start_gate; sleep 2
# 제어 FIFO: 드라이버가 링크·로컬 reset·Edge 재시작을 요청(실제 링크 단절 = veth_e down). 호스트 네트워크는 건드리지 않는다.
( while read -r cmd < "$OUT/ctl.fifo"; do
    case "$cmd" in
      down) ip link set veth_e down; echo "down $(date +%s.%N)" >> "$OUT/link_events.txt";;
      up) ip link set veth_e up; echo "up $(date +%s.%N)" >> "$OUT/link_events.txt";;
      reset) $TS python3 -s "$HERE/d2_edge_link_nodes.py" reset >> "$OUT/reset.log" 2>&1; echo "reset $(date +%s.%N)" >> "$OUT/link_events.txt";;
      gate_restart) kill -KILL "$(cat "$OUT/gate.pid")" 2>/dev/null; sleep 0.5; start_gate; echo "gate_restart $(date +%s.%N)" >> "$OUT/link_events.txt";;
      done) break;;
    esac
  done ) & FP=$!
set +e; CN env ROS_DOMAIN_ID=220 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE" ROS_DISCOVERY_SERVER="$ROS_DISCOVERY_SERVER" D2_OUT="$OUT" \
  bash -c "source /opt/ros/humble/setup.bash; source '$WS/install/dist/setup.bash'; exec $TS python3 -s -u '$HERE/d2_edge_link_nodes.py' driver" 2>&1 | tee "$OUT/driver.log"; RC=${PIPESTATUS[0]}
timeout 1 bash -c "echo done > '$OUT/ctl.fifo'" 2>/dev/null || true; sleep 0.5   # 읽는 쪽이 이미 끝났으면 FIFO 쓰기가 영원히 막히므로 timeout 으로 제한(이전 실행 3건이 여기서 멈춰 프로세스가 남았다)
GP="$(cat "$OUT/gate.pid" 2>/dev/null)"; for p in $P $GP $FP; do kill $p 2>/dev/null; done; sleep 1; for p in $P $GP $FP; do kill -KILL $p 2>/dev/null; done; kill $C 2>/dev/null
sleep 0.5
# 잔류 점검: Gate 재시작으로 생긴 고아 프로세스까지 포함
{ echo "--- leftover owned processes ---"; for p in $P $GP $FP; do kill -0 $p 2>/dev/null && echo "ALIVE $p"; done; ps -eo pid,args | grep -E "edge_gate_d2_link|fast-discovery-server -i 0 -l 10.77.0.1" | grep -v grep | sed "s/^/STRAY /"; echo "(none above = clean)"; } | tee -a "$OUT/driver.log"
exit $RC
