#!/usr/bin/env bash
# 격리 가상망 1회 시험: Edge netns ↔ veth ↔ Central netns (비특권 user+net namespace, 물리 NIC·Wi-Fi·Tailscale·기본 RMW 무변경).
# 사용: vnet_run.sh <rmw: fastrtps|cyclonedds> "<netem 인자|none>" <발행 초> <단절 초(0=없음)> <결과 JSON 경로>
#  - netem은 veth 양 끝(양방향)에 같은 조건을 건다. 단절은 발행 5초 뒤 Edge 쪽 veth를 내렸다 올린다.
#  - Fast DDS는 UDP 전용 프로파일: 두 netns가 /dev/shm을 공유해 SHM 전송이 가상 링크를 우회하는 것을 막는다(필수).
set -eo pipefail
if [ "${1:-}" != "--inner" ]; then exec unshare -rn "$0" --inner "$@"; fi
shift
RMW="$1"; NETEM="$2"; DUR="$3"; OUTAGE="$4"; OUT="$5"
HERE="$(cd "$(dirname "$0")" && pwd)"
source "$HERE/../edge_gate/common.sh"
ip link set lo up
unshare -n sleep $((DUR + 30)) & C=$!; sleep 0.3
ip link add veth_e type veth peer name veth_c
ip link set veth_c netns $C
ip addr add 10.77.0.1/24 dev veth_e; ip link set veth_e up; ip route add 224.0.0.0/4 dev veth_e
nsenter -t $C -n --preserve-credentials sh -c "ip link set lo up; ip addr add 10.77.0.2/24 dev veth_c; ip link set veth_c up; ip route add 224.0.0.0/4 dev veth_c"
if [ "$NETEM" != "none" ]; then
  tc qdisc add dev veth_e root netem $NETEM
  nsenter -t $C -n --preserve-credentials tc qdisc add dev veth_c root netem $NETEM
fi
export ROS_DOMAIN_ID=220 ROS_LOCALHOST_ONLY=0
case "$RMW" in
  fastrtps) export RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE="$HERE/../transport/fastdds_udp_only.xml" ;;
  cyclonedds) export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ;;
  *) echo "unknown rmw $RMW"; exit 2 ;;
esac
LOG=$(mktemp -d)
nsenter -t $C -n --preserve-credentials env | grep -q ROS_DOMAIN_ID || true
nsenter -t $C -n --preserve-credentials python3 -u "$HERE/sensor_monitor.py" $((DUR + 6)) > "$LOG/mon.txt" 2>&1 &
M=$!
sleep 1
if [ "$OUTAGE" != "0" ]; then (sleep $((2 + 5)); ip link set veth_e down; sleep "$OUTAGE"; ip link set veth_e up) & fi
python3 -u "$HERE/sensor_pub.py" "$DUR" > "$LOG/pub.txt" 2>&1 || true
wait $M || true
grep MONITOR_JSON "$LOG/mon.txt" | sed 's/^MONITOR_JSON //' > "$OUT" || { echo "monitor failed:"; tail -5 "$LOG/mon.txt"; }
tail -1 "$LOG/pub.txt"
kill $C 2>/dev/null || true
rm -rf "$LOG"
