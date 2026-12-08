#!/usr/bin/env bash
# [D1 파생] 분산 작업트리 `scripts/distributed/vnet/vnet2_run.sh`(읽기 전용 원본)를 복사해, 발행기·감시기를 D1 용(`d1_edge.py`·`d1_central.py`: 실제 H107 Depth + /ctrl 제어 메시지)으로 바꾸고
# 인자 `<depth: none|raw|zstd3|rvl>` 와 `$FRAMES_NPZ` 를 추가했다. 망 구성(비특권 user+net namespace, veth, netem)·RMW 환경·Zenoh 라우터 배치·정리 로직은 원본과 같다.
# 격리 가상망 1회 시험 v2: Edge netns ↔ veth ↔ Central netns (비특권 user+net namespace — 물리 NIC·Wi-Fi·Tailscale·기본 RMW 무변경).
# v1(vnet_run.sh)과 같은 망 구성·발행기(sensor_pub.py)·QoS를 쓰고, 다음을 추가로 기록한다:
#   - 표본별 원자료(sensor_monitor_v2.py) → Data Age·오래된 샘플·백로그·복구 시간 계산용
#   - 단절 시작/종료 벽시각(link_events.txt)
#   - veth 바이트·패킷 카운터(발행 구간 전후, ip -j -s link: netns 기준 netlink 값)
#   - 프로세스 CPU·RSS(proc_sampler.py)
# 사용: vnet3_run.sh <rmw: fastrtps|fastrtps_tuned|cyclonedds|zenoh> "<netem|none>" <발행 초> <단절 초(0=없음)> <출력 폴더> <depth>
#  - 단절: 발행 시작 후 5 s에 Edge veth를 내렸다가 올린다(v1과 같은 시점).
#  - Fast DDS는 UDP 전용(두 netns가 /dev/shm을 공유해 SHM이 가상 링크를 우회하는 것을 막음). Zenoh는 rmw_zenoh 기본값이 SHM 꺼짐.
#  - Zenoh: netns마다 라우터(rmw_zenohd)를 두고 Central 라우터가 Edge 라우터(10.77.0.1:7447)에 연결 — 호스트마다 라우터 1개인
#    rmw_zenoh 권장 배치를 흉내. 설정은 ZENOH_CONFIG_OVERRIDE 환경 변수로 이 프로세스에만 준다(설치된 기본 설정 파일 무변경).
set -eo pipefail
if [ "${1:-}" != "--inner" ]; then exec unshare -rn "$0" --inner "$@"; fi
shift
RMW="$1"; NETEM="$2"; DUR="$3"; OUTAGE="$4"; OUT="$5"; DEPTH="$6"; FRAMES_NPZ=${FRAMES_NPZ:?FRAMES_NPZ 필요}
HERE="$(cd "$(dirname "$0")" && pwd)"; VN='/home/USER_NAME/school/2026-2/Capstone1_limo_distributed_20261126/scripts/distributed'
mkdir -p "$OUT"
source "$VN/edge_gate/common.sh"
ip link set lo up
unshare -n sleep $((DUR + 40)) & C=$!; sleep 0.3
ip link add veth_e type veth peer name veth_c
ip link set veth_c netns $C
ip addr add 10.77.0.1/24 dev veth_e; ip link set veth_e up; ip route add 224.0.0.0/4 dev veth_e
CN() { nsenter -t $C -n --preserve-credentials "$@"; }
CN sh -c "ip link set lo up; ip addr add 10.77.0.2/24 dev veth_c; ip link set veth_c up; ip route add 224.0.0.0/4 dev veth_c"
if [ "$NETEM" != "none" ]; then
  tc qdisc add dev veth_e root netem $NETEM
  CN tc qdisc add dev veth_c root netem $NETEM
fi
export ROS_DOMAIN_ID=220 ROS_LOCALHOST_ONLY=0
unset FASTRTPS_DEFAULT_PROFILES_FILE ZENOH_CONFIG_OVERRIDE
ZPIDS=""
case "$RMW" in
  fastrtps) export RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE="$VN/transport/fastdds_udp_only.xml" ;;
  fastrtps_tuned) export RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE="$VN/transport/fastdds_udp_tuned_hb.xml" ;;
  cyclonedds) export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ;;
  zenoh)
    export RMW_IMPLEMENTATION=rmw_zenoh_cpp
    ZENOH_CONFIG_OVERRIDE='listen/endpoints=["tcp/0.0.0.0:7447"]' /opt/ros/humble/lib/rmw_zenoh_cpp/rmw_zenohd > "$OUT/zenohd_edge.log" 2>&1 &
    ZPIDS="$!"
    # 주의: 셸 함수(CN)를 &로 돌리면 $!가 서브셸 PID가 되어 종료 시 라우터가 남는다(2026-11-26 누수 결함) → nsenter를 직접 실행.
    nsenter -t $C -n --preserve-credentials env ZENOH_CONFIG_OVERRIDE='listen/endpoints=["tcp/0.0.0.0:7447"];connect/endpoints=["tcp/10.77.0.1:7447"]' \
      /opt/ros/humble/lib/rmw_zenoh_cpp/rmw_zenohd > "$OUT/zenohd_central.log" 2>&1 &
    ZPIDS="$ZPIDS $!"
    sleep 2 ;;
  *) echo "unknown rmw $RMW"; exit 2 ;;
esac
env | grep -E '^(RMW_IMPLEMENTATION|FASTRTPS_DEFAULT_PROFILES_FILE|ZENOH_CONFIG_OVERRIDE|ROS_DOMAIN_ID)=' > "$OUT/env.txt" || true
python3 "$VN/vnet/proc_sampler.py" "$OUT/proc.csv" edge=d1_edge.py central=d1_central.py zenohd=rmw_zenohd &
SAMP=$!
CN python3 -s -u "$HERE/d1_central.py" $((DUR + 8)) "$DEPTH" "$FRAMES_NPZ" "$OUT/samples_central.csv" > "$OUT/central.txt" 2>&1 &
M=$!
sleep 1
linkstats() { echo "{\"t\":$(date +%s.%N),\"edge\":$(ip -j -s link show veth_e),\"central\":$(CN ip -j -s link show veth_c)}"; }
linkstats > "$OUT/link_before.json"
: > "$OUT/link_events.txt"
if [ "$OUTAGE" != "0" ]; then
  # d1_edge.py는 시작 후 discovery 2 s + 다음 정수초+0.5 s부터 발행 → 약 2.5~3.5 s 뒤 발행 시작. 그 뒤 약 5 s에 단절.
  (sleep 8; echo "down $(date +%s.%N)" >> "$OUT/link_events.txt"; ip link set veth_e down; sleep "$OUTAGE";
   ip link set veth_e up; echo "up $(date +%s.%N)" >> "$OUT/link_events.txt") &
fi
python3 -s -u "$HERE/d1_edge.py" "$DUR" "$DEPTH" "$FRAMES_NPZ" "$OUT/samples_edge.csv" > "$OUT/pub.txt" 2>&1 || true
linkstats > "$OUT/link_after.json"
wait $M || true
kill $SAMP 2>/dev/null || true
for p in $ZPIDS; do kill $p 2>/dev/null || true; done
sleep 0.5
for p in $ZPIDS; do kill -0 $p 2>/dev/null && { echo "zenohd $p still alive" >> "$OUT/cleanup.txt"; kill -9 $p 2>/dev/null || true; }; done
kill $C 2>/dev/null || true
tail -1 "$OUT/pub.txt"; tail -1 "$OUT/central.txt"
