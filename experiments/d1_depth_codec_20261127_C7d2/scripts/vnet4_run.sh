#!/usr/bin/env bash
# [D1-2 파생: vnet3_run.sh → vnet4_run.sh] 추가: ① 센서·제어 그룹(ctl)과 Depth 그룹을 *서로 다른 RMW* 로 동시에 돌리는 용도별 혼합 구성(같은 RMW 면 단일 프로세스 쌍) ② 환경변수 XML_OVERRIDE(Fast DDS 프로파일 교체), DEPTH_QOS, CORRUPT_PCT, POLICY 전달 ③ 원인 분석용 계측: /proc/net/snmp(UDP RcvbufErrors·IP Reasm/Frag) 전후, `tc -s qdisc`(netem 실제 드롭), CAPTURE=1 이면 tcpdump(헤더만) → UDP/IP 단편 통계.
# [vnet3 설명] [D1 파생] 분산 작업트리 `scripts/distributed/vnet/vnet2_run.sh`(읽기 전용 원본)를 복사해, 발행기·감시기를 D1 용(`d1_edge.py`·`d1_central.py`: 실제 H107 Depth + /ctrl 제어 메시지)으로 바꾸고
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
RMW_CTL="$1"; RMW_DEPTH="$2"; NETEM="$3"; DUR="$4"; OUTAGE="$5"; OUT="$6"; DEPTH="$7"; FRAMES_NPZ=${FRAMES_NPZ:?FRAMES_NPZ 필요}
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
if [ -n "${MTU:-}" ]; then ip link set veth_e mtu "$MTU"; CN ip link set veth_c mtu "$MTU"; fi   # [E5] 실제 Tailscale 경로 MTU 1280 을 흉내(가상 veth 한정)
{ ip -o link show veth_e | grep -o "mtu [0-9]*" | sed "s/^/veth_e /"; CN ip -o link show veth_c | grep -o "mtu [0-9]*" | sed "s/^/veth_c /"; } > "$OUT/mtu.txt"   # (수정) netns 안에서 /sys 는 호스트 sysfs 라 veth_c 가 안 보임 → ip 로 읽는다
if [ "$NETEM" != "none" ]; then
  tc qdisc add dev veth_e root netem $NETEM
  CN tc qdisc add dev veth_c root netem $NETEM
fi

set_rmw() {   # 현재 셸(서브셸)의 RMW 환경을 지정. XML_OVERRIDE 가 있으면 Fast DDS 프로파일로 사용
  unset FASTRTPS_DEFAULT_PROFILES_FILE ZENOH_CONFIG_OVERRIDE
  case "$1" in
    fastrtps) export RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE="${XML_OVERRIDE:-$VN/transport/fastdds_udp_only.xml}" ;;
    fastrtps_tuned) export RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE="${XML_OVERRIDE:-$VN/transport/fastdds_udp_tuned_hb.xml}" ;;
    cyclonedds) export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; if [ -n "${CYCLONE_URI:-}" ]; then export CYCLONEDDS_URI="$CYCLONE_URI"; fi ;;   # (수정) `[ -n .. ] && ..` 는 URI 가 없을 때 종료 코드 1 → set -e 로 서브셸이 즉시 죽어 Cyclone 프로세스가 아예 안 떴다(첫 실행의 Cyclone 포함 48회 무효)
    zenoh) export RMW_IMPLEMENTATION=rmw_zenoh_cpp ;;
    *) echo "unknown rmw $1"; exit 2 ;;
  esac
}
# [E4 시험용] IP 단편 재조립 한도·타임아웃을 *이 시험용 private netns 안에서만* 바꾼다(호스트·실제 NIC 설정 불변, sudo 아님: 비특권 user namespace 가 소유한 netns 의 sysctl).
if [ -n "${IPFRAG_HIGH:-}" ]; then echo "$IPFRAG_HIGH" > /proc/sys/net/ipv4/ipfrag_high_thresh; echo $((IPFRAG_HIGH * 3 / 4)) > /proc/sys/net/ipv4/ipfrag_low_thresh; CN sh -c "echo $IPFRAG_HIGH > /proc/sys/net/ipv4/ipfrag_high_thresh; echo $((IPFRAG_HIGH * 3 / 4)) > /proc/sys/net/ipv4/ipfrag_low_thresh"; fi
if [ -n "${IPFRAG_TIME:-}" ]; then echo "$IPFRAG_TIME" > /proc/sys/net/ipv4/ipfrag_time; CN sh -c "echo $IPFRAG_TIME > /proc/sys/net/ipv4/ipfrag_time"; fi
{ echo "ipfrag_high=$(cat /proc/sys/net/ipv4/ipfrag_high_thresh) ipfrag_time=$(cat /proc/sys/net/ipv4/ipfrag_time) (edge ns)"; CN sh -c 'echo ipfrag_high=$(cat /proc/sys/net/ipv4/ipfrag_high_thresh) ipfrag_time=$(cat /proc/sys/net/ipv4/ipfrag_time) "(central ns)"'; } > "$OUT/ipfrag_sysctl.txt"
export ROS_DOMAIN_ID=220 ROS_LOCALHOST_ONLY=0
ZPIDS=""
if [ "$RMW_CTL" = zenoh ] || [ "$RMW_DEPTH" = zenoh ]; then
  ( ZENOH_CONFIG_OVERRIDE='listen/endpoints=["tcp/0.0.0.0:7447"]' exec /opt/ros/humble/lib/rmw_zenoh_cpp/rmw_zenohd > "$OUT/zenohd_edge.log" 2>&1 ) &
  ZPIDS="$!"
  nsenter -t $C -n --preserve-credentials env ZENOH_CONFIG_OVERRIDE='listen/endpoints=["tcp/0.0.0.0:7447"];connect/endpoints=["tcp/10.77.0.1:7447"]' \
    /opt/ros/humble/lib/rmw_zenoh_cpp/rmw_zenohd > "$OUT/zenohd_central.log" 2>&1 &
  ZPIDS="$ZPIDS $!"
  sleep 2
fi
{ echo "RMW_CTL=$RMW_CTL RMW_DEPTH=$RMW_DEPTH NETEM=$NETEM DEPTH=$DEPTH DEPTH_QOS=${DEPTH_QOS:-be} CORRUPT_PCT=${CORRUPT_PCT:-0} POLICY=${POLICY:-safe} XML_OVERRIDE=${XML_OVERRIDE:-} CYCLONE_URI=${CYCLONE_URI:-}"; } > "$OUT/env.txt"
python3 "$VN/vnet/proc_sampler.py" "$OUT/proc.csv" edge=d1_edge2.py central=d1_central2.py zenohd=rmw_zenohd &
SAMP=$!
snmp() { cat /proc/net/snmp; }
{ snmp; } > "$OUT/snmp_edge_before.txt"; CN cat /proc/net/snmp > "$OUT/snmp_central_before.txt"
TDPID=""
if [ "${CAPTURE:-0}" = 1 ]; then python3 "$HERE/pcap_lite.py" veth_e "$OUT/edge.pcap" > "$OUT/pcap_lite.log" 2>&1 & TDPID=$!; sleep 0.5; fi
if [ "$RMW_CTL" = "$RMW_DEPTH" ]; then PAIRS="all:$RMW_CTL"; else PAIRS="ctl:$RMW_CTL depth:$RMW_DEPTH"; fi
MPIDS=""
for pr in $PAIRS; do
  g=${pr%%:*}; r=${pr#*:}
  ( set_rmw "$r"; exec nsenter -t $C -n --preserve-credentials python3 -s -u "$HERE/d1_central2.py" $((DUR + 8)) "$DEPTH" "$FRAMES_NPZ" "$OUT/samples_central_$g.csv" "$g" > "$OUT/central_$g.txt" 2>&1 ) &
  MPIDS="$MPIDS $!"
done
sleep 1
linkstats() { echo "{\"t\":$(date +%s.%N),\"edge\":$(ip -j -s link show veth_e),\"central\":$(CN ip -j -s link show veth_c)}"; }
linkstats > "$OUT/link_before.json"
: > "$OUT/link_events.txt"
if [ "$OUTAGE" != "0" ]; then
  (sleep 8; echo "down $(date +%s.%N)" >> "$OUT/link_events.txt"; ip link set veth_e down; sleep "$OUTAGE";
   ip link set veth_e up; echo "up $(date +%s.%N)" >> "$OUT/link_events.txt") &
fi
EPIDS=""
for pr in $PAIRS; do
  g=${pr%%:*}; r=${pr#*:}
  ( set_rmw "$r"; exec python3 -s -u "$HERE/d1_edge2.py" "$DUR" "$DEPTH" "$FRAMES_NPZ" "$OUT/samples_edge_$g.csv" "$g" > "$OUT/pub_$g.txt" 2>&1 ) &
  EPIDS="$EPIDS $!"
done
for p in $EPIDS; do wait $p || true; done
linkstats > "$OUT/link_after.json"
snmp > "$OUT/snmp_edge_after.txt"; CN cat /proc/net/snmp > "$OUT/snmp_central_after.txt"
tc -s qdisc show dev veth_e > "$OUT/qdisc_edge.txt" 2>&1 || true; CN tc -s qdisc show dev veth_c > "$OUT/qdisc_central.txt" 2>&1 || true
for p in $MPIDS; do wait $p || true; done
if [ -n "$TDPID" ]; then kill $TDPID 2>/dev/null || true; wait $TDPID 2>/dev/null || true; fi   # (수정) 기록기가 이미 죽었어도 set -e 로 스크립트가 중단되지 않게
kill $SAMP 2>/dev/null || true
for p in $ZPIDS; do kill $p 2>/dev/null || true; done
sleep 0.5
for p in $ZPIDS; do kill -0 $p 2>/dev/null && { echo "zenohd $p still alive" >> "$OUT/cleanup.txt"; kill -9 $p 2>/dev/null || true; }; done
kill $C 2>/dev/null || true
for pr in $PAIRS; do g=${pr%%:*}; tail -1 "$OUT/pub_$g.txt"; tail -1 "$OUT/central_$g.txt"; done
